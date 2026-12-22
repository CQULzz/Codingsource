"""Read-only Scout registration and upstream TARE in a local, isolated ROS graph."""
from collections import defaultdict
import argparse
from hashlib import sha256
import json
from pathlib import Path
import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path as RosPath, Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32, Header, Int32MultiArray
from rcl_interfaces.srv import GetParameters, ListParameters
from scout_perception import bag, messages

WS = Path("/mnt/data/lzz/Orin/workspace")
TARE = WS/"build/sim/tare_r1"
NATIVE = WS/"indoor_arm64/install/native"
REAL = Path("/mnt/data/lzz/Scout_project/home/lzz/rosbag2_2026_09_01-16_40_20")
PREFIX = "/tare_readonly_81/"
PLANNERS = {
    "upstream": ("tare_planner_node", "e67be3d644a3b09a203b17ff81647adb1bf64c096463b5158af4d6dba81ccb73"),
    "declared": ("tare_frontier_bound", "a59d742e72b61a12056b8069690b95aa6188a430b4e33a5aab817926a3497da9"),
}
CONFIG = TARE/"src/config/indoor.yaml"


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def checked(condition, msg):
    if not condition:
        raise RuntimeError(msg)


def mapped(*names):
    return [item for n in names for item in ("-r", "/"+n+":="+PREFIX+n)]


def terrain(package, name):
    launch = NATIVE/"share"/package/"launch"/(package+".launch")
    xml = ET.parse(launch)
    command = [str(NATIVE/"lib"/package/name), "--ros-args"]
    for setting in xml.findall("node/param"):
        value = setting.attrib["value"]
        if value == "$(var checkTerrainConn)":
            value = xml.find("arg[@name='checkTerrainConn']").attrib["default"]
        command += ["-p", setting.attrib["name"]+":="+value]
    return command + mapped("state_estimation","registered_scan","terrain_map","terrain_map_ext",
                            "map_clearing","cloud_clearing","joy")


def packet(item, previous):
    scan, base, lidar, origin, bounds = item
    ns = bag.time_ns(scan)
    checked(bounds[0] <= ns <= bounds[1], "registration timestamp outside bracket")
    points = bag.xyz(scan)
    intensity, = [f for f in scan.fields if f.name == "intensity" and f.datatype == 7]
    values = np.ndarray((scan.height,scan.width), dtype=">f4" if scan.is_bigendian else "<f4",
                        buffer=scan.data, offset=intensity.offset,
                        strides=(scan.row_step,scan.point_step)).ravel()
    keep = np.isfinite(points).all(axis=1) & np.isfinite(values)
    world = points[keep] @ lidar[:3,:3].T + lidar[:3,3]
    header = Header(frame_id="map", stamp=scan.header.stamp)
    registered = messages.cloud(header, np.column_stack((world,values[keep])))
    odom, _ = messages.odom_tf(header, lidar)
    odom.child_frame_id = "sensor"
    if previous is not None:
        last_ns, last = previous
        checked(last_ns < ns, "non-monotonic input")
        vel = lidar[:3,:3].T @ (lidar[:3,3]-last[:3,3]) * (1.e9/(ns-last_ns))
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, vel)
    row = dict(stamp_ns=ns, bracket_ns=bounds, origin=origin.tolist(), base_xyz=base[:3,3].tolist(),
               lidar_xyz=lidar[:3,3].tolist(), raw_points=len(points), registered_points=len(world),
               raw_sha256=sha256(scan.data).hexdigest(), registered_sha256=sha256(registered.data).hexdigest())
    return odom, registered, row, (ns,lidar)


def xyz(p):
    return [p.x,p.y,p.z]


def run(out, frame_count, variant):
    checked(os.environ.get("ROS_DOMAIN_ID") == "81" and os.environ.get("ROS_LOCALHOST_ONLY") == "1"
            and os.environ.get("RMW_IMPLEMENTATION") == "rmw_cyclonedds_cpp", "require isolated domain 81")
    filename, expected = PLANNERS[variant]
    exe = TARE/"build"/filename
    checked(digest(exe) == expected, "unexpected TARE")
    checked(digest(CONFIG) == "9ad02bf2ba6f4827146cd80c94a9ad50edce6cadd24fdd2eca650633b02c354e", "config mismatch")
    checked(frame_count >= 5 and frame_count % 5 == 0, "choose a positive multiple of five scans")
    commands = dict(terrain=terrain("terrain_analysis","terrainAnalysis"),
                    extended=terrain("terrain_analysis_ext","terrainAnalysisExt"),
                    native=[str(exe), "--ros-args", "--params-file", str(CONFIG)] + mapped(
                        "state_estimation_at_scan","registered_scan","terrain_map","terrain_map_ext",
                        "global_path","local_path","global_path_full","exploration_path","way_point",
                        "runtime","runtime_breakdown","exploration_finish","start_exploration",
                        "joy","reset_waypoint","navigation_boundary","sensor_coverage_planner/nogo_boundary",
                        "sensor_coverage_planner/coverage_boundary"))
    manifest = dict(variant=variant, commands=commands, binaries={name:digest(Path(args[0])) for name,args in commands.items()},
                    config_sha256=digest(CONFIG), bag=str(REAL), metadata_sha256=digest(REAL/"metadata.yaml"),
                    prefix=PREFIX, domain=81, localhost=True, n_frames=frame_count)
    (out/"inputs.json").write_text(json.dumps(manifest,indent=2))
    proc, seen, inputs = {}, defaultdict(list), []
    frames = bag.frames(REAL)
    first = next(frames)
    start = time.monotonic()
    rclpy.init(args=[])
    node = rclpy.create_node("tare_readonly_audit")
    log = (out/"observations.jsonl").open("x")
    index = 0

    def receive(name, msg):
        data = dict(topic=name, prefix_frames=index, elapsed_s=round(time.monotonic()-start,6))
        if hasattr(msg, "header"):
            data.update(stamp_ns=bag.time_ns(msg), frame=msg.header.frame_id)
        if isinstance(msg, PointStamped):
            data["xyz"] = xyz(msg.point)
        elif isinstance(msg, PointCloud2):
            data["points"] = msg.height*msg.width
        elif isinstance(msg, RosPath):
            data["xyz"] = [xyz(p.pose.position) for p in msg.poses]
        elif isinstance(msg, Int32MultiArray):
            data["ms"] = list(msg.data)
        else:
            data["data"] = msg.data
        seen[name].append(data)
        print(json.dumps(data, allow_nan=False), file=log, flush=True)

    def wait_ready(condition, label):
        deadline = time.monotonic()+25
        while not condition():
            for name,p in proc.items():
                checked(p.poll() is None, f"{name} quit during {label}: {p.returncode}")
            checked(time.monotonic() < deadline, "timeout waiting for "+label)
            rclpy.spin_once(node,timeout_sec=.025)

    try:
        pub = {name:node.create_publisher(cls,PREFIX+name,5) for name,cls in
               (("state_estimation",Odometry),("state_estimation_at_scan",Odometry),("registered_scan",PointCloud2))}
        for name,cls in (("terrain_map",PointCloud2),("terrain_map_ext",PointCloud2),
                         ("way_point",PointStamped),("global_path",RosPath),("local_path",RosPath),
                         ("runtime",Float32),("runtime_breakdown",Int32MultiArray),("exploration_finish",Bool)):
            node.create_subscription(cls, PREFIX+name, lambda m,n=name:receive(n,m), 10)
        client = node.create_client(ListParameters,"/tare_planner_node/list_parameters")
        for name,command in commands.items():
            with (out/(name+".log")).open("xb") as stream:
                proc[name] = subprocess.Popen(command,stdin=subprocess.DEVNULL,stdout=stream,stderr=subprocess.STDOUT,
                                              cwd=out,start_new_session=True)
        wait_ready(lambda: pub["state_estimation_at_scan"].get_subscription_count() >= 1, "planner odometry")
        previous = None
        odom, scan, row, previous = packet(first, previous)
        def send_pose(od):
            od.child_frame_id = "sensor"
            pub["state_estimation"].publish(od)
            od.child_frame_id = "sensor_at_scan"
            pub["state_estimation_at_scan"].publish(od)
        send_pose(odom)
        wait_ready(lambda: pub["registered_scan"].get_subscription_count() == 3
                   and pub["state_estimation"].get_subscription_count() == 2
                   and node.count_subscribers(PREFIX+"terrain_map") >= 3
                   and node.count_subscribers(PREFIX+"terrain_map_ext") >= 2
                   and client.service_is_ready(), "native graph")
        req = ListParameters.Request()
        req.depth = 0
        ans = client.call_async(req)
        wait_ready(ans.done, "native parameter list")
        declared = sorted(ans.result().result.names)
        (out/"declared.json").write_text(json.dumps(declared,indent=2))
        checked("kAutoStart" in declared and "kCheckTerrainCollision" in declared, "unrecognized parameter list")
        get = node.create_client(GetParameters,"/tare_planner_node/get_parameters")
        wait_ready(get.service_is_ready, "TARE parameter service")
        names = [n for n in ("kAutoStart", "kCheckTerrainCollision", "kUseTerrainHeight", "kUseFrontier")
                 if n in declared]
        values = get.call_async(GetParameters.Request(names=names))
        wait_ready(values.done, "read back TARE settings")
        effective = {key:val.bool_value for key,val in zip(names,values.result().values) if val.type == 1}
        checked(effective["kAutoStart"] and effective["kCheckTerrainCollision"], "wrong native profile")
        checked(("kUseFrontier" in declared) == (variant == "declared"), "wrong variant")
        if variant == "declared":
            checked(effective["kUseFrontier"], "YAML did not activate declared parameter")
        wait_ready(lambda: len(seen["way_point"]) == 1, "startup waypoint")
        actual = seen["way_point"][0]["xyz"]
        axis = previous[1][:2,0]
        expected_initial = previous[1][:2,3] + 12.*axis/np.linalg.norm(axis)
        checked(np.linalg.norm(expected_initial-actual[:2]) < 1.e-5, "startup preceded first measured pose")
        checked(node.count_publishers("/way_point") == 0 and node.count_publishers("/cmd_vel") == 0,
                "unexpected unisolated waypoint or control publisher")
        for index in range(1,frame_count+1):
            if index > 1:
                odom, scan, row, previous = packet(next(frames),previous)
            send_pose(odom)
            pub["registered_scan"].publish(scan)
            row["index"] = index
            inputs.append(row)
            print(json.dumps(dict(topic="input",**row)), file=log, flush=True)
            for name in ("terrain_map","terrain_map_ext"):
                wait_ready(lambda: len(seen[name]) >= index, name)
                # AEDE rounds the ROS epoch through double seconds.
                checked(abs(seen[name][-1]["stamp_ns"]-row["stamp_ns"]) <= 512, "terrain clock mismatch")
            if index % 5 == 0:
                wait_ready(lambda: all(len(seen[n]) >= index//5 for n in
                           ("runtime_breakdown","runtime","local_path","global_path","exploration_finish"))
                           and len(seen["way_point"]) >= index//5+1, "computed TARE path")
        summary = dict(source="real_fixed_trajectory",domain=81, frame_count=index,
                       variant=variant, effective_bool_parameters=effective,
                       first_ns=inputs[0]["stamp_ns"],last_ns=inputs[-1]["stamp_ns"],
                       first_sensor_xyz=inputs[0]["lidar_xyz"],last_sensor_xyz=inputs[-1]["lidar_xyz"],
                       counts={k:len(v) for k,v in seen.items()}, kUseFrontier_declared="kUseFrontier" in declared,
                       startup_only=seen["way_point"][0]["xyz"],
                       computed_waypoints=[q["xyz"] for q in seen["way_point"][1:]],
                       local_poses=[len(q["xyz"]) for q in seen["local_path"]],
                       global_poses=[len(q["xyz"]) for q in seen["global_path"]],
                       runtime_breakdown_ms=[q["ms"] for q in seen["runtime_breakdown"]],
                       finished=[q["data"] for q in seen["exploration_finish"]])
        checked(all(summary["local_poses"]) and len(summary["computed_waypoints"]) == frame_count//5,
                "empty or missing plans")
        return summary
    finally:
        for p in proc.values():
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in proc.values():
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                p.terminate()
                p.wait(timeout=5)
        (out/"exit.json").write_text(json.dumps({k:p.returncode for k,p in proc.items()}))
        frames.close()
        node.destroy_node()
        rclpy.shutdown()
        log.close()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("out",type=Path)
    cli.add_argument("--frames",type=int,default=15)
    cli.add_argument("--variant", choices=tuple(PLANNERS), default="upstream")
    args = cli.parse_args()
    result = run(args.out,args.frames,args.variant)
    result["process_exits"] = json.loads((args.out/"exit.json").read_text())
    checked(result["process_exits"]["native"] == 0, "TARE did not exit normally")
    result["all_clean_shutdown"] = not any(result["process_exits"].values())
    (args.out/"summary.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    print(json.dumps(result,allow_nan=False))
