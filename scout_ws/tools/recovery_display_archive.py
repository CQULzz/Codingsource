"""Review independently recorded Indoor retreat decisions. No planner or vehicle control."""
from hashlib import sha256
from math import dist
from pathlib import Path
from zipfile import ZipFile
import json

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from door_display_archive import audit_markers, visual_config as door_config
from scout_navigation.messages import decode_grid, path, stamped, xytheta
from scout_perception import bag
from scout_perception.messages import elevation, odom_tf

EVIDENCE = Path(__file__).resolve().parents[1] / "evidence/sim/indoor_door_recovery01"
ARCHIVE = Path(json.loads((EVIDENCE/"location.json").read_bytes())["archive"])
START, END = 754, 1097
MISSING = (351, 553)
KEYS = {
    776: ("measured_retreat", "原路回退  ·  车头朝外，前进离开"),
    798: ("observation_detour", "已退 0.88 m  ·  核准绕行"),
    805: ("observation_detour", "绕行中  ·  余段重验通过"),
    900: ("measured_hub", "绕行段到位  ·  新观察段"),
    1027: ("measured_retreat", "第二次回退  ·  计划倒车 1.12 m"),
    1055: ("measured_hub", "已退 1.12 m  ·  改选实测枢纽段"),
    1097: (None, "无核准路径  ·  尚未穿过开口"),
}
PINS = {
    "history.json": "a61fc58f87664e0d23294090debe8e786d7f3d64af8a3ff5411b23a97792f4e0",
    "wire_review.json": "d8fca28ea14401183e989f15177bb698756737558665d45bbceca40f4cf4c720",
    "passage.json": "135032a271974a37cf412a0da823ef104155a924c96195e0549805c7a2bdef7a",
    "continuous_overlap.json": "30de08e2b70bfd0755589f9c4efef823b952a9a1dda2c30d5e6519e4d42a7af3",
}


def verify(source, expected):
    digest = sha256()
    with source.open("rb") as f:
        for block in iter(lambda: f.read(1048576), b""):
            digest.update(block)
    if digest.hexdigest() != expected:
        raise ValueError(f"Changed source {source}")


def context():
    for name, digest in PINS.items():
        verify(EVIDENCE/name, digest)
    history, wire, passage, overlap = [json.loads((EVIDENCE/k).read_bytes()) for k in PINS]
    pins = history["sha256"]
    if (history["missing_observation_for_report_ns"] != [v*100_000_000 for v in MISSING]
            or wire["matched_both"] != END or not wire["all_executor_receipts_matched"]
            or passage["trajectory_sha256"] != pins["trajectory.jsonl"]
            or overlap["trajectory_sha256"] != pins["trajectory.jsonl"]
            or passage["audit_sha256"] != pins["audit.jsonl"]):
        raise ValueError("Unexpected trial, gaps or executor coverage")
    for name in ("audit.jsonl", "trajectory.jsonl", "rejection_cdr.json", "rejection_cdr.zip"):
        verify(ARCHIVE/name, pins[name])
    verify(ARCHIVE/"wire.zip", wire["wire_zip_sha256"])
    verify(ARCHIVE/"wire_index.json", wire["index_sha256"])
    body, door = passage["passage"]["body"], overlap["opening"]
    if body["passed"] or door["x_m"] != passage["entry_x_m"] or door["y_m"] != [
            passage["entry_y_m"], passage["exit_y_m"]]:
        raise ValueError("Wrong aperture or passage record")
    return dict(x=door["x_m"], y=door["y_m"], length=body["length_m"], width=body["width_m"])


def visual_config(bounds):
    config = door_config(bounds)
    vis = config["Visualization Manager"]
    vis["Views"]["Current"].update({"X": 1.73, "Y": 14.86, "Scale": 118,
                                    "Name": "Indoor retreat archive"})
    for layer in vis["Displays"]:
        if layer.get("Topic", {}).get("Value") in ("/scout/global_path", "/scout/selected_leg"):
            layer["Enabled"] = layer["Value"] = False
    # Disable tools that publish manual goals or alter an initial pose.
    vis["Tools"] = [t for t in vis["Tools"] if t.get("Class", "").split("/")[-1]
                    not in ("SetGoal", "SetInitialPose", "PublishPoint")]
    return config


def read(db, pin, kind):
    raw = db.read(pin["name"])
    if sha256(raw).hexdigest() != pin["sha256"]:
        raise ValueError("Changed recording " + pin["name"])
    return deserialize_message(raw, kind)


def frames(bounds, check_sample, selected=None):
    wanted = set(KEYS) if selected is None else {selected}
    if not wanted.issubset(KEYS):
        raise ValueError("Select an archived, verified recovery frame")
    last = max(wanted)
    manifest = json.loads((ARCHIVE/"rejection_cdr.json").read_bytes())
    observations = manifest["frames"]
    if (manifest["count"] != 350 or manifest["total_pairs"] != 1095
            or set(observations) != {str(v*100_000_000) for v in range(1, END+1) if v not in MISSING}):
        raise ValueError("Unexpected original coverage or modified gaps")
    index = json.loads((ARCHIVE/"wire_index.json").read_bytes())
    track = [json.loads(s) for s in (ARCHIVE/"trajectory.jsonl").read_bytes().splitlines()]
    if len(track) != END+1:
        raise ValueError("Unexpected entity readbacks")
    audit = {}
    with (ARCHIVE/"audit.jsonl").open() as stream:
        for sample in map(json.loads, stream):
            topic = sample["topic"]
            if topic not in ("ht", "odom", "elevation", "goal", "path", "navigation_status"):
                continue
            row = sample["result"] if topic == "navigation_status" else sample
            key = topic, row["stamp_ns"]
            if key in audit:
                raise ValueError(f"Duplicate audit entry {key}")
            audit[key] = row
    # Never draw across an observation gap. The first anchor is a recorded pose,
    # also named in v776. No cumulative map or area is reconstructed here.
    trail = []
    with ZipFile(ARCHIVE/"rejection_cdr.zip") as sensors, ZipFile(ARCHIVE/"wire.zip") as wire:
        for i in range(START, last+1):
            stamp = i*100_000_000
            pair, issued = observations[str(stamp)], index[str(stamp)]
            od = read(sensors, pair["/scout/odom"], Odometry)
            row = json.loads(read(wire, issued["navigation_status"], String).data)
            pose, hdr = od.pose.pose, od.header
            measured = xytheta(pose)
            if (row["version"] != i or row["stamp_ns"] != stamp or row["map_ns"] != stamp
                    or hdr.frame_id != "map" or bag.time_ns(od) != stamp
                    or track[i-1]["stamp_ns"] != stamp or track[i]["source_status"] != row
                    or not issued["navigation_status"]["matches_executor"]
                    or dist(measured, track[i-1]["odom_xyyaw"]) > 1.e-7
                    or dist(measured, row["measured_pose"][:3]) > 1.e-7
                    or row != audit["navigation_status", stamp]):
                raise ValueError(f"Unmatched readback or decision at v{i}")
            trail.append(measured)
            if i in (798, 1055):
                start, length, sign = (776, .88, 1) if i == 798 else (1027, 1.12, -1)
                measured_distance = sum(dist(a[:2], b[:2]) for a, b in
                                        zip(trail[start-START:-1], trail[start-START+1:]))
                if (abs(measured_distance-length) > 1.e-7
                        or any(a["signed_m"]*sign <= 0 for a in track[start:i])):
                    raise ValueError("Measured retreat differs from the archived caption")
            if i not in wanted:
                if i+1 in wanted:
                    yield i, row, None, {}
                continue
            ht = read(sensors, pair["/scout/ht"], GridMap)
            route = read(wire, issued["path"], RosPath)
            if (row.get("prefix_source") != KEYS[i][0] or not issued["path"]["map_frame"]
                    or len(route.poses) != row["path_poses"] or len(route.poses) != issued["path"]["poses"]
                    or bool(route.poses) != row["ok"] or ht.header != hdr or route.header != hdr
                    or any(p.header != hdr for p in route.poses)):
                raise ValueError(f"Wrong plan or grid at v{i}")
            z = pose.position.z
            content = dict(ht=ht, odom=od, path=route, goal=stamped(hdr, row["requested_goal"], z+.15),
                           elevation=elevation(hdr, decode_grid(ht)))
            for name, msg in content.items():
                check_sample(msg, audit[name, stamp])
            _, tf = odom_tf(hdr, bag.matrix(pose.orientation, pose.position))
            content.update(trajectory=path(hdr, trail, z+.06), door_audit=audit_markers(hdr, pose, bounds))
            yield i, row, [tf], content


def caption(row, bounds, previous):
    from door_display_archive import caption as geometry_caption
    from scout_bringup.mission_display import measured_change, plan_text, target_text
    i = row["version"]
    lines = [f"回退归档  v{i}  ·  {i/10:.1f} s  ·  无控制", KEYS[i][1], target_text(row)]
    if row["ok"]:
        lines.append(f"白线  核准 {row['path_m']:.2f} m  ·  {row['path_poses']} 个姿态")
        lines.append(plan_text(row))
    else:
        lines.append("连续拒绝  ·  局部路径为空")
    change = measured_change(previous, row, False)
    if not change:
        raise ValueError("Missing previous measured pose")
    lines.extend([change, "紫线  v754 起的连续里程", *geometry_caption(row, bounds)])
    return lines
