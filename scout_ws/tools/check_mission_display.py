#!/usr/bin/env python3
"""Display registered GPU snapshots and matching archived navigation receipts in isolated RViz."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from math import dist
from zipfile import ZipFile
import json
import os
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster
from rviz_2d_overlay_msgs.msg import OverlayText
from visualization_msgs.msg import MarkerArray

from scout_bringup.audit import Audit, event
from scout_bringup.mission_display import MissionDisplay
from scout_bringup.launch_system import rviz_environment, share
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine, quantize
from scout_navigation.lattice import next_state
from scout_navigation.messages import decode_grid, markers, observed, path, stamped, xytheta
from scout_navigation.terrain import world
from scout_perception import bag
from scout_perception.messages import grid, elevation, odom_tf

WS = Path(__file__).resolve().parents[1]


class ArchiveDisplay(MissionDisplay):
    """Keep screenshots identifiable when separated from the adjacent JSON."""
    def __init__(self, replay, garage, opening, second, recovery=False, october=False):
        super().__init__(replay, garage)
        self.opening = opening
        self.second = second
        self.recovery = recovery
        self.october = october

    def lines(self, row):
        if self.recovery:
            from recovery_display_archive import KEYS, caption
            previous = self.latest
            self.latest = row
            return caption(row, self.opening, previous) if row["version"] in KEYS else []
        text = super().lines(row)
        if self.october:
            from october_display_archive import annotate
            return annotate(text, row)
        mode = "车库归档" if self.garage else "探索归档" if "goal_type" in row else "导航归档"
        if not self.replay:
            text[0] = f"{mode}    v{row['version']}   ·   {row['stamp_ns']/1e9:.1f} s"
        if self.opening is not None:
            from door_display_archive import caption
            text.extend(caption(row, self.opening))
        if self.second:
            text[0] = text[0].replace("回放 · 无控制", "实录归档 · 无控制")
            text.append("青点  ·  v198 路径评分通过格")
            text.append("原始路径  ·  白线局部，橙线全局" if row["version"] == 198 else
                        "粉点  ·  旧路径 30 项低分，涉及 28 格")
        return text


def check_topic_sample(msg, archived):
    for k, value in event(msg).items():
        expected = archived[k]
        if value == expected:
            continue
        if not np.allclose(value, expected, atol=1.e-7, rtol=0):
            raise ValueError((archived["topic"], k, value, expected))


def frames():
    """Use the original observation order, without loading a GPU or recomputing perception."""
    log = WS / "evidence/replay/aligned55.jsonl"
    with log.open() as lines:
        events = list(map(json.loads, lines))
    recorded = [r["result"] for r in events if r["topic"] == "navigation_status"]
    if len(recorded) != 55:
        raise ValueError("Incomplete navigation archive")
    source_bag = Path(os.getenv("SCOUT_ASSETS", "/mnt/data/lzz/Scout_project/home/lzz"))
    lidar_frames = bag.frames(source_bag / "rosbag2_2026_09_01-16_40_20")
    engine = Engine("auto")
    for i, row in enumerate(recorded, 1):
        points, recorded_base, sensor, _, _ = next(lidar_frames)
        source = WS / f"evidence/perception/registered/frame_{i:04d}.npz"
        packet, pose = load_packet(source)
        engine.ingest(packet, pose)
        result = engine.plan()
        for key in ("version", "stamp_ns", "status", "word", "path_m", "path_poses", "connectors",
                    "measured_m2", "sites", "changes", "good_arcs"):
            if result[key] != row[key]:
                raise ValueError((i, key, result[key], row[key]))
        if dist(row["measured_pose"][:3], pose[:3]) > 1.e-7:
            raise ValueError(f"Pose mismatch at {i}")
        if i in (35, 36, 37, 55):
            with np.load(source) as data:
                base = data["base"]
                if (bag.time_ns(points) != row["stamp_ns"]
                        or not np.allclose(recorded_base, base, rtol=0, atol=1.e-10)
                        or not np.allclose(sensor, data["lidar"], rtol=0, atol=1.e-10)):
                    raise ValueError(f"Original scan transform changed at {i}")
            hdr = Header(frame_id="map")
            hdr.stamp.sec, hdr.stamp.nanosec = divmod(row["stamp_ns"], 10**9)
            z = float(base[2, 3])
            odom, tf = odom_tf(hdr, base)
            _, lidar_tf = odom_tf(hdr, sensor)
            lidar_tf.child_frame_id = points.header.frame_id
            road, candidates = markers(hdr, engine, z+.13)
            content = dict(ht=grid(hdr, packet), elevation=elevation(hdr, packet), odom=odom,
                           observed=observed(hdr, engine.mission, z-.02),
                           untraversed=observed(hdr, engine.mission, z+.01, undriven=True),
                           trajectory=path(hdr, engine.trajectory, z+.06), roadmap=road,
                           exploration_targets=candidates, global_path=path(hdr, engine.hubs, z+.16),
                           path=path(hdr, engine.path, z))
            if engine.target:
                content["goal"] = stamped(hdr, engine.target, z+.15)
            for sample in events:
                if sample.get("stamp_ns") == row["stamp_ns"] and sample["topic"] in content:
                    check_topic_sample(content[sample["topic"]], sample)
            # Show the unmodified raw bag cloud using the archived sensor TF.
            # It includes body returns excluded by online GPU preprocessing.
            content["points"] = points
            yield i, row, [tf, lidar_tf], content
        else:
            yield i, row, None, {}
    lidar_frames.close()


def indoor_frames():
    """Only reconstruct a complete recorded probe or a fully empty rejected plan."""
    folder = WS / "evidence/sim/indoor_door_probe01"
    manifest = json.loads((folder / "rejection_cdr.json").read_text())
    with (folder / "audit.jsonl").open() as log:
        data = [r for r in map(json.loads, log) if r["topic"] in (
            "navigation_status", "odom", "ht", "goal", "global_path", "path")]
    rows = {x["result"]["version"]: x["result"] for x in data if x["topic"] == "navigation_status"}
    with ZipFile(folder / "rejection_cdr.zip") as archive:
        for i in (719, 946):
            yield i-1, rows[i-1], None, {}
            row = rows[i]
            stamp = row["stamp_ns"]
            by_topic = {r["topic"]: r for r in data if r.get("stamp_ns") == stamp}
            content = {}
            for name, cls in (("ht", GridMap), ("odom", Odometry)):
                pin = manifest["frames"][str(stamp)]["/scout/" + name]
                cdr = archive.read(pin["name"])
                if sha256(cdr).hexdigest() != pin["sha256"]:
                    raise ValueError(f"Archive changed at {stamp} {name}")
                content[name] = deserialize_message(cdr, cls)
            odom = content["odom"]
            hdr, pose = odom.header, odom.pose.pose
            _, tf = odom_tf(hdr, bag.matrix(pose.orientation, pose.position))
            z = pose.position.z
            measured = xytheta(pose)
            if dist(row["measured_pose"][:3], measured) > 1.e-7:
                raise ValueError("Odometry differs from navigation receipt")
            points, hops = [], []
            if i == 719:
                if row["ingress"] or row["terminal_word"] or row["revalidated"] or by_topic["global_path"]["poses"] != 2:
                    raise ValueError("Only the complete, two-waypoint lattice probe can be reconstructed")
                state = tuple(row["grid_root"])
                points = [measured]
                hops = [world(state)]
                for action in row["word"]:
                    state = next_state(state, action)
                    points.append(world(state))
                if list(state) != row["probe_proof"]["end"]:
                    raise ValueError("Probe endpoint mismatch")
                hops.append(world(state))
            content.update(path=path(hdr, points, z), global_path=path(hdr, hops, z+.16),
                           goal=stamped(hdr, row["requested_goal"], z+.15))
            for name, msg in content.items():
                check_topic_sample(msg, by_topic[name])
            content["elevation"] = elevation(hdr, decode_grid(content["ht"]))
            content["trajectory"] = path(hdr, [rows[j]["measured_pose"] for j in range(1, i+1)], z+.06)
            yield i, row, [tf], content


def exploration_frames(root_changes):
    """Rebuild decisions causally from 87 original paired wire observations."""
    folder = WS / "evidence/sim/pair87_capture/frozen87"
    manifest = json.loads((folder / "observations.json").read_text())
    capture = folder / "observations.zip"
    if manifest["count"] != 87 or sha256(capture.read_bytes()).hexdigest() != manifest["sha256"]:
        raise ValueError("Incomplete or changed 87-frame observation trace")
    with (folder / "audit.jsonl").open() as log:
        events = list(map(json.loads, log))
    rows = {r["result"]["version"]: r["result"] for r in events if r["topic"] == "navigation_status"}
    engine = Engine(mode="exploration", sim_prior=True)
    with ZipFile(capture) as archive, (folder / "trajectory.jsonl").open() as tr:
        for i in range(1, 88):
            row, step = rows[i], json.loads(next(tr))
            stamp = i*100_000_000
            if row["stamp_ns"] != stamp or step["stamp_ns"] != stamp:
                raise ValueError(f"Missing paired observation at {i}")
            content = {}
            for name, cls in (("ht", GridMap), ("odom", Odometry)):
                pin = manifest["frames"][str(stamp)]["/scout/" + name]
                cdr = archive.read(pin["name"])
                if sha256(cdr).hexdigest() != pin["sha256"]:
                    raise ValueError(f"Changed {name} at {i}")
                content[name] = deserialize_message(cdr, cls)
            odom, ht = content["odom"], content["ht"]
            pose, hdr = odom.pose.pose, odom.header
            if (bag.time_ns(odom) != stamp or bag.time_ns(ht) != stamp
                    or dist(step["odom_xyyaw"], xytheta(pose)) > 1.e-7):
                raise ValueError(f"Stamp or pose mismatch at {i}")
            packet = decode_grid(ht)
            v = odom.twist.twist.linear.x
            if step["state"] == "reached":
                if step["source_version"] != i-1:
                    raise ValueError("Unexpected feedback version")
                engine.feedback("reached")
            engine.ingest(packet, xytheta(pose), (1 if v > 0 else -1) if abs(v) > .025 else None)
            result = json.loads(json.dumps(engine.plan()))
            for k in ("version", "stamp_ns", "status", "ok", "word", "connectors", "path_m", "path_poses",
                      "measured_pose", "target", "measured_cells", "measured_m2", "untraversed_m2",
                      "sites", "good_arcs", "changes", "decision_version", "exploration_candidates", "directional_gates",
                      "swept_support_cells", "continuation_trials", "verified_continuations", "successor"):
                if result[k] != row[k]:
                    raise ValueError((i, k, result[k], row[k]))
            if result["grid_root"] != row["grid_root"]:
                # A carried plan was checked again from the measured pose. The
                # latest ingress can propose a same-centre pivot as an unused root.
                actual = result["measured_pose"]
                pivot = [*quantize(actual[:3]), actual[3]]
                if not (result["status"] == "revalidated" and result["decision_version"] < i
                        and dist(world(pivot)[:2], actual[:2]) < 1.e-10 and result["grid_root"] == pivot):
                    raise ValueError((i, "unexpected grid root change", result["grid_root"], row["grid_root"]))
                root_changes.append(dict(version=i, archived=row["grid_root"], current=pivot))
                print(f"v{i} carried plan unchanged, tentative root {row['grid_root']} -> {pivot}")
            if i not in (22, 62, 87):
                yield i, row, None, {}
                continue
            _, tf = odom_tf(hdr, bag.matrix(pose.orientation, pose.position))
            z = pose.position.z
            road, candidates = markers(hdr, engine, z+.13)
            content.update(elevation=elevation(hdr, packet),
                           observed=observed(hdr, engine.mission, z-.02),
                           untraversed=observed(hdr, engine.mission, z+.01, undriven=True),
                           trajectory=path(hdr, engine.trajectory, z+.06), roadmap=road,
                           exploration_targets=candidates, global_path=path(hdr, engine.hubs, z+.16),
                           goal=stamped(hdr, engine.target, z+.15), path=path(hdr, engine.path, z))
            for sample in events:
                if sample.get("stamp_ns") == stamp and sample["topic"] in content:
                    check_topic_sample(content[sample["topic"]], sample)
            yield i, row, [tf], content


def own_window(proc):
    import re
    for line in subprocess.check_output(["xwininfo", "-root", "-tree"], text=True).splitlines():
        if "scout_bringup/rviz/scout.rviz" not in line or "RViz" not in line:
            continue
        wid = line.strip().split()[0]
        owner = subprocess.check_output(["xprop", "-id", wid, "_NET_WM_PID"], text=True)
        if re.search(r"=\s*" + str(proc.pid) + r"$", owner.strip()):
            return wid
    return None


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--indoor", action="store_true", help="Show the archived Indoor probe and refusal")
    mode.add_argument("--exploration", action="store_true", help="Recompute the archived 87-frame exploration")
    mode.add_argument("--second", action="store_true", help="Review checked gates on real scans 198 and 199")
    mode.add_argument("--sensor", action="store_true", help="Read the archived Indoor sensor-probe wire capture")
    mode.add_argument("--recovery", action="store_true", help="Show archived retreat and rerouting decisions")
    mode.add_argument("--october", action="store_true", help="Review October LiDAR and recorded plans from v20 to v23")
    parser.add_argument("--frame", type=int, help="Hold a selected --recovery or --october frame")
    mode.add_argument("--garage", choices=["up", "down"], help="Show the recorded 10 m slope transition")
    parser.add_argument("--transition-only", action="store_true", help="Show only Garage v169")
    parser.add_argument("--overhead", action="store_true", help="Use the Garage overhead preset")
    parser.add_argument("--check-only", action="store_true", help="No DDS or RViz. Check archive consistency.")
    parser.add_argument("--capture", type=Path, help="Optional local RViz-only window capture executable")
    args = parser.parse_args()
    root_changes = []
    opening = None
    if (args.overhead or args.transition_only) and not args.garage:
        parser.error("--overhead and --transition-only require --garage")
    if args.frame is not None and not (args.recovery or args.october):
        parser.error("--frame requires --recovery or --october")
    if args.october:
        import october_display_archive as october
        choices = october.KEYS + october.EXTRA
        if args.frame is not None and args.frame not in choices:
            parser.error("Choose an October frame from " + str(choices))
        samples = list(october.frames(check_topic_sample, args.frame))
    elif args.recovery:
        import recovery_display_archive as door
        if args.frame is not None and args.frame not in door.KEYS:
            parser.error("Choose a verified recovery frame from " + str(tuple(door.KEYS)))
        opening = door.context()
        samples = list(door.frames(opening, check_topic_sample, args.frame))
    elif args.second:
        import second_display_archive as secondary
        samples = list(secondary.frames(check_topic_sample))
    elif args.sensor:
        import door_display_archive as door
        opening = door.geometry()
        samples = list(door.frames(opening, check_topic_sample))
    elif args.garage:
        import garage_display_archive as archive
        samples = list(archive.frames(args.garage, check_topic_sample))
    else:
        samples = list(indoor_frames() if args.indoor else
                       exploration_frames(root_changes) if args.exploration else frames())
    if args.check_only:
        for i, row, tf, content in samples:
            if tf and (not args.transition_only or i == 169):
                print(i, row["status"], len(content["path"].poses),
                      len(content["global_path"].poses) if "global_path" in content else "no global route archived")
        return
    if (args.recovery or args.october) and not args.directory:
        from tempfile import mkdtemp
        prefix = "scout_october_" if args.october else "scout_recovery_"
        args.directory = Path(mkdtemp(prefix=prefix))/"view"
        print("Archive display record", args.directory, flush=True)
    if not args.directory:
        parser.error("Select a new output directory")
    if (os.getenv("ROS_DOMAIN_ID") != "85" or os.getenv("ROS_LOCALHOST_ONLY") != "1"
            or os.getenv("ROS_DISCOVERY_SERVER") or os.getenv("CYCLONEDDS_URI")):
        raise ValueError("Requires the isolated local replay domain 85")
    args.directory.mkdir(exist_ok=False, parents=True)
    rclpy.init(args=["--ros-args", "-p", "output_file:=''", "-p", "show_overlay:=true",
                     "-p", "garage_display:=" + str(bool(args.garage)).lower(),
                     "-p", "replay_display:=" + str(not (args.indoor or args.exploration or args.garage or args.sensor or args.recovery)).lower()])
    node = Audit()
    node.display = ArchiveDisplay(node.display.replay, node.garage, opening, args.second, args.recovery, args.october)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    panel, selected, charts = [], [], []
    node.create_subscription(OverlayText, "/scout/coverage_display", lambda x: panel.append(x.text), qos)
    node.create_subscription(MarkerArray, "/scout/selected_leg", lambda x: selected.append(x), qos)
    node.create_subscription(OverlayText, "/scout/measured_history", lambda x: charts.append(x.text), qos)
    tf_pub = TransformBroadcaster(node)
    pubs = {}
    proc = None
    config = share("scout_bringup", "rviz", "scout.rviz")
    if args.garage or args.sensor or args.second or args.recovery or args.october:
        import yaml
        settings = (october.visual_config() if args.october else secondary.visual_config() if args.second
                    else door.visual_config(opening)
                    if args.sensor or args.recovery else archive.visual_config(args.garage, args.overhead))
        custom = args.directory.resolve() / "scout_bringup/rviz/scout.rviz"
        custom.parent.mkdir(parents=True)
        custom.write_text(yaml.safe_dump(settings, allow_unicode=True, sort_keys=False))
        config = str(custom)
    def pump(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.015)
    def publish(topic, msg):
        if topic not in pubs:
            pubs[topic] = node.create_publisher(type(msg), "/scout/" + topic, qos)
        pubs[topic].publish(msg)
    try:
        pump(1.)
        if any(node.count_publishers("/scout/"+t) for t in ("ht","odom","navigation_status","path")):
            raise RuntimeError("The replay domain already has Scout publishers")
        with (args.directory / "rviz.log").open("xb") as log:
            proc = subprocess.Popen(["rviz2", "-d", config], env={**os.environ, **rviz_environment()},
                                    stdout=log, stderr=subprocess.STDOUT)
        until = time.monotonic() + 20.
        while (node.count_subscribers("/scout/coverage_display") < 2
               or (not (args.garage or args.recovery) and node.count_subscribers("/scout/selected_leg") < 2)
               or ((args.second or args.october) and node.count_subscribers("/scout/route_checks") < 1)
               or (args.garage and node.count_subscribers("/scout/garage/vehicle") < 1)
               or ((args.sensor or args.recovery) and node.count_subscribers("/scout/door_audit") < 1)
               or (args.exploration and node.count_subscribers("/scout/measured_history") < 2)):
            if time.monotonic() > until or proc.poll() is not None:
                raise RuntimeError("RViz did not connect")
            pump(.1)
        for i, row, tf, content in samples:
            if proc.poll() is not None:
                raise RuntimeError("RViz exited unexpectedly")
            if not tf or (args.transition_only and i != 169):
                node.display.lines(row)
                node.history.update(row)
                continue
            for key, msg in content.items():
                publish(key, msg)
            tf_pub.sendTransform(tf)
            publish("navigation_status", String(data=json.dumps(row)))
            for _ in range(3):
                pump(.44)
                tf_pub.sendTransform(tf)
                if "points" in content:
                    publish("points", content["points"])
            pump(.2)
            if not panel or f"v{i} " not in panel[-1]:
                raise RuntimeError("Stale visual topic")
            active = []
            if "global_path" in content:
                route = [event(p)["xyz"] for p in content["global_path"].poses]
                if not selected or any(m.header != content["global_path"].header for m in selected[-1].markers):
                    raise RuntimeError("Missing or stale waypoint indication")
                active = [m.ns for m in selected[-1].markers if m.action == m.ADD]
                moving = any(dist(a[:2], b[:2]) >= .001 for a, b in zip(route, route[1:]))
                if bool(active) != moving or (moving and not row["ok"]):
                    raise RuntimeError("Waypoint indication did not match the route")
            info = dict(frame=i, text=panel[-1], markers=active, status=row["status"],
                        topics=sorted(content), scope=("Archived Indoor HT, odometry, goal and controller-independent "
                            "plan recovered from the recorded action word. No active simulator or control."
                            if args.indoor else "Raw bag LiDAR via recorded TF, archived GPU maps, receipts "
                            "and recomputed route checked against the original run. No control."))
            if args.october:
                info.update(scope="October fixed recording. Raw bag LiDAR with recorded calibration and ENU "
                            "at the cloud header, no per-point deskew. Archived HT, odometry and original paths. "
                            "The marked cell is for offline review only. No full roadmap, new inference, planning or control.",
                            archive=str(october.ARCHIVE), seal=october.SEAL, cell=october.CELL,
                            cell_flags=october.flag(decode_grid(content["ht"]), i),
                            odom=event(content["odom"]), raw_cloud=event(content["points"]),
                            path=event(content["path"]), global_path=event(content["global_path"]),
                            trajectory=event(content["trajectory"]), changes=row["changes"], reason=row.get("why"))
            if args.second:
                info.update(scope="Original bag scans and TF with archived HT, odometry, status and both complete "
                            "paths from the second acquisition. No full roadmap, live planner, inference or control. "
                            "Each marker tests v198 gates on this frame.", archive=str(secondary.ARCHIVE),
                            path=event(content["path"]), global_path=event(content["global_path"]),
                            waypoints=[xytheta(p.pose) for p in content["global_path"].poses],
                            checked_cells=event(content["route_checks"])["markers"])
            if args.recovery:
                info.update(scope="Archived Indoor recovery01. Original HT, odometry, status and local path. "
                            "Odometry trail starts at v754, after both gaps. No reconstructed global route, "
                            "cumulative map, active simulation, inference, control or planning.",
                            archive=str(door.ARCHIVE), gaps=door.MISSING, trail_start=door.START,
                            geometry=opening, path=event(content["path"]), trajectory=event(content["trajectory"]),
                            source_status=row["prefix_source"] if row["ok"] else row["status"])
            if args.sensor:
                info.update(scope="Recorded Indoor sensor-probe HT, odometry, status and local Path. "
                            "Aperture and measured body shown for evaluation only. No live planning, "
                            "simulation, cloud stream, control or inference. Global route from complete "
                            "two-point or empty message summaries.", geometry=opening,
                            path=event(content["path"]), trajectory=event(content["trajectory"]))
            if args.garage:
                info.update(scope="Garage archive. HT, odometry, status and full local path from original CDR. "
                            "XYZ trajectory from measured odometry, goal checked against the wire summary. "
                            "No global route, active simulator, control, cloud stream or inference.",
                            grade=args.garage, overhead=args.overhead, path=event(content["path"]),
                            trajectory=event(content["garage/trajectory"]))
            if args.exploration:
                if not charts or charts[-1] != node.history.chart() or len(node.history.samples) != i:
                    raise RuntimeError("Stale coverage chart")
                info.update(scope="Recovered from 87 paired HT and odometry CDR observations. Decisions, "
                            "candidate headings and failures recomputed from the prefix. No live simulator, "
                            "raw cloud stream, controller or new inference.", chart=charts[-1],
                            tentative_root_changes=[r for r in root_changes if r["version"] <= i],
                            candidates=event(content["exploration_targets"])["markers"])
            (args.directory / f"v{i}.json").write_text(json.dumps(info, indent=2, ensure_ascii=False)+"\n")
            print(info, flush=True)
            if args.capture:
                wid = own_window(proc)
                if not wid:
                    raise RuntimeError("No matching RViz window owned by this trial")
                from PIL import Image
                frame = args.directory / f"v{i}.png"
                for attempt in range(4):
                    subprocess.run([str(args.capture), wid, str(frame)], check=True)
                    with Image.open(frame) as picture:
                        if picture.convert("RGB").getbbox():
                            break
                    frame.rename(args.directory / f"v{i}_empty{attempt}.png")
                    pump(1.)
                else:
                    raise RuntimeError("No rendered RViz pixels")
            elif (args.recovery or args.october) and args.frame is not None:
                print("Close RViz to end this single-frame review.", flush=True)
                while proc.poll() is None and rclpy.ok():
                    pump(.20)
            else:
                pump(4.)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=18.)
            print("RViz exit", proc.returncode)


if __name__ == "__main__":
    main()
