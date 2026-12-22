"""Inspect the archived verification and withdrawal in real LiDAR recording 16_38_58."""
from contextlib import closing
from hashlib import sha256
from pathlib import Path
import json
import sys
import re

from geometry_msgs.msg import Point
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from scout_bringup.launch_system import share
from scout_navigation.messages import decode_grid, path, stamped, xytheta
from scout_perception import bag
from scout_perception.messages import elevation, odom_tf


def visual_config():
    data = yaml.safe_load(Path(share("scout_bringup", "rviz", "scout.rviz")).read_text())
    vis = data["Visualization Manager"]
    vis["Views"]["Current"].update({"Target Frame": "map", "Scale": 150,
                                    "X": -11.92, "Y": -7.52, "Name": "Recorded withdrawal"})
    hidden = {"/scout/observed", "/scout/exploration_targets", "/scout/untraversed"}
    for layer in vis["Displays"]:
        topic = layer.get("Topic", {}).get("Value")
        if topic in hidden:
            layer["Enabled"] = layer["Value"] = False
        if topic == "/scout/roadmap":
            layer["Name"] = "v198 route checks (audit)"
            layer["Topic"]["Value"] = "/scout/route_checks"
        if layer["Name"] == "HT headings":
            for channel in layer["Displays"]:
                channel["Enabled"] = channel["Value"] = channel["Color Layer"] == "s1"
        if layer["Name"] == "Scout":
            layer["Length"] = .35
        if topic == "/scout/path":
            layer["Name"] = "Recorded local path"
            layer["Line Width"] = .036
    return data


def locations(header, readers, version, z, packet):
    """Plot distinct XY cells. A cell is pink if any applicable check is low at this frame."""
    cx, cy, step = packet["xy"]
    ox, oy = 120 + round(cx/step), 120 + round(cy/step)
    tested, low = set(), set()
    failures = 0
    for row in readers:
        x, y, direction, threshold = row["key"]
        if not (0 <= ox-x < 241 and 0 <= oy-y < 241):
            raise ValueError("Gate reader lies outside this map")
        score = float(packet["s"][direction, ox-x, oy-y])
        if score != row[f"score{version}"] or threshold/100 != row["threshold"]:
            raise ValueError(f"Different gate evidence at {version}: {(x,y,direction)}")
        xy = (x*step, y*step)
        tested.add(xy)
        if score < threshold/100:
            low.add(xy)
            failures += 1
    if len(tested) != 108 or (failures, len(low)) != ((0,0) if version == 198 else (30,28)):
        raise ValueError("Changed assessment of the v198 path")
    out = MarkerArray()
    for cells, name, size, color in ((tested-low, "ok", .028, (.34, .92, 1.)),
                                     (low, "low", .05, (1., .17, .48))):
        marker = Marker(header=header, ns=name, id=0, type=Marker.SPHERE_LIST,
                        action=Marker.ADD if cells else Marker.DELETE)
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = *color, 1.
        marker.points = [Point(x=x, y=y, z=z+.83) for x, y in sorted(cells)]
        out.markers.append(marker)
    return out


ARCHIVE = Path("/mnt/data/scout_research_20261219/real86.3mx6dmo1")


def load(name):
    return json.loads((ARCHIVE/name).read_bytes())


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def checked_inputs():
    """The first acquisition constrains only the comparison, never supplies a missing wire pose."""
    ws = Path(__file__).resolve().parents[1]
    sys.path[:0] = [str(ws / "tools/inspect_scout"), str(ws / "src/scout_perception/test")]
    try:
        from real667_path import ROOT, audit
        from archive_second import read_frame
    finally:
        del sys.path[:2]
    checked = audit()
    config, summary = load("manifest.json"), load("summary.json")
    log = (ARCHIVE/"replay.log").read_text()
    started = dict(re.findall(r"\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]", log))
    exited = dict(re.findall(r"\[INFO\] \[([^\]]+)\]: process has finished cleanly \[pid (\d+)\]", log))
    listener = json.loads((ARCHIVE/"listener.log").read_text().splitlines()[-1])
    if (len(started) != 3 or started != exited or load("sealed.json")["source_drift"]
            or not summary["frames"] == summary["same_stamp_ack"] == config["frames"] == listener["frame"] == 667
            or listener["stamp"] != summary["last"]["stamp_ns"]
            or digest(ARCHIVE/"frames.jsonl") != "f9f8360b775bf79205445090e8c847e2537d50e21f779245b5fab53565d8ef08"
            or digest(ARCHIVE/"manifest.json") != "2e174e23f2bd920186ada5d84b7e73334fdbff05e78577742fe69655ebbd352c"
            or digest(ARCHIVE/"replay.jsonl") != "20c026be9835ed8c949574aa7507ff682211550b082b850d2057c821c3c0a2b7"
            or config["reference_sha256"] != digest(ROOT/"capture.jsonl")
            or config["metadata_sha256"] != digest(Path(config["bag"])/"metadata.yaml")):
        raise ValueError("Incomplete or changed second acquisition")
    return checked, read_frame, Path(config["bag"])


def frames(check_sample):
    checked, read_frame, source = checked_inputs()
    events = list(map(json.loads, (ARCHIVE/"replay.jsonl").read_bytes().splitlines()))
    index = list(map(json.loads, (ARCHIVE/"frames.jsonl").read_bytes().splitlines()))
    nav = [r["result"] for r in events if r["topic"] == "navigation_status"]
    if len(nav) != 667 or len(index) != 667:
        raise ValueError("Incomplete acquisition")
    for pin, row, old in zip(index, nav, checked["rows"], strict=True):
        if not (pin["frame"] == row["version"] == old["frame"]
                and pin["ns"] == row["stamp_ns"] == old["stamp_ns"]
                and pin["state"] == row["status"] == old["status"]):
            raise ValueError("Different frame, time or decision in the later recording")
    track = []
    with closing(bag.frames(source)) as clouds:
        for i, (row, pin) in enumerate(zip(nav[:199], index[:199], strict=True), 1):
            raw, base, sensor, _, _ = next(clouds)
            stamp = bag.time_ns(raw)
            if (stamp != row["stamp_ns"] or stamp != pin["ns"] or pin["frame"] != i
                    or row["version"] != i or not np.allclose(base[:2, 3], row["measured_pose"][:2],
                                                             atol=1.e-9, rtol=0)):
                raise ValueError(f"Different original scan or odometry at {i}")
            track.append((row["measured_pose"], float(base[2, 3])))
            if i < 198:
                yield i, row, None, {}
                continue
            wire = read_frame(ARCHIVE, pin)
            actions = json.loads(wire["actions"].data)
            if (json.loads(wire["navigation_status"].data) != row or any(row[k] != v for k,v in actions.items())
                    or any(row[k] != checked["recorded"][f"nav{i}"][k]
                           for k in ("word", "status", "changes", "path_m", "requested_goal"))):
                raise ValueError(f"Different actions or status at {i}")
            actual = [xytheta(p.pose) for p in wire["path"].poses]
            coarse = [xytheta(p.pose)[:2] for p in wire["global_path"].poses]
            if i == 198:
                if (not np.allclose(actual, checked["path"], rtol=0, atol=1.e-8)
                        or not np.allclose(coarse, checked["global_xy"], rtol=0, atol=1.e-8)):
                    raise ValueError("Wire paths do not agree with the audited route")
            elif actual or coarse:
                raise ValueError("Expected both paths to be cleared at v199")
            ht = wire["ht"]
            hdr = ht.header
            if any(ps.header != hdr for k in ("path", "global_path") for ps in wire[k].poses):
                raise ValueError("A path pose has a different timestamp or frame")
            z = track[-1][1]
            _, tf = odom_tf(hdr, base)
            _, lidar = odom_tf(hdr, sensor)
            lidar.child_frame_id = raw.header.frame_id
            original = {e["topic"]: e for e in events if e.get("stamp_ns") == stamp}
            content = {k:wire[k] for k in ("ht", "odom", "path", "global_path")}
            packet = decode_grid(ht)
            content.update(elevation=elevation(hdr, packet), goal=stamped(hdr, row["requested_goal"], z+.15))
            for name, msg in content.items():
                check_sample(msg, original[name])
            trajectory = path(hdr, [], z)
            trajectory.poses = [stamped(hdr, pose, height) for pose, height in track]
            content.update(trajectory=trajectory, points=raw,
                           route_checks=locations(hdr, checked["readers"], i, z, packet))
            yield i, row, [tf, lidar], content
