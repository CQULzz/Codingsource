"""Visualize a sealed October replay from original LiDAR, odometry and recorded ROS paths."""
from collections import Counter
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sys

from geometry_msgs.msg import Point
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from scout_bringup.launch_system import share
from scout_navigation.messages import decode_grid, path, stamped, xytheta
from scout_perception import bag
from scout_perception.messages import elevation, odom_tf

WS = Path(__file__).resolve().parents[1]
ARCHIVE = Path("/mnt/data/scout_research_20261219/oct86.dnbiagm2")
CHECKS = WS/"evidence/perception/october_resume.bPRqj6uf"
SEAL = "1c06bd8b42f1e7ac20c89155ad5744cbe6a084df98b3f029672e5a7f4425602d"
VISUAL = "e48b4cf8dc36a8557d52300dc0f227acf2889abef4279c8f4f91c277a01aeee0"
AUTH = "48c13f579d25fd03ddcf18fc8ad9eaf2816b9a4fc94ee09f8acad2071c154351"
KEYS = (20, 21, 22, 23)
EXTRA = (26,)
CELL = (27, -73)


def checked(file, digest):
    payload = file.read_bytes()
    if sha256(payload).hexdigest() != digest:
        raise ValueError(f"Changed October replay input {file}")
    return payload


def context():
    seal = json.loads(checked(ARCHIVE/"sealed.json", SEAL))
    manifest = json.loads(checked(CHECKS/"oct86_visual_manifest.json", VISUAL))
    audit = json.loads(checked(CHECKS/"oct86_authorization.json", AUTH))
    if not manifest["archive"] == audit["archive"] == str(ARCHIVE):
        raise ValueError("Wrong recording")
    files = {k:checked(ARCHIVE/k, h) for k,h in seal["sha256"].items()}
    config = json.loads(files["manifest.json"])
    source = WS/"src/scout_perception/test"
    for name in ("archive_second.py", "october_input.py"):
        checked(source/name, config["source_sha256"][str((source/name).relative_to(WS))])
    sys.path.insert(0, str(source))
    try:
        from archive_second import read_frame
        import october_input
    finally:
        sys.path.pop(0)
    summary = json.loads(files["summary.json"])
    if (not seal["frames"] == summary["frames"] == summary["same_stamp_ack"] == config["frames"] == 358
            or seal["raw_cdr"] != 2148 or seal["lock_version"] != 20
            or config["control"] or config["profile"]["sim_prior"] or config["bag"] != str(october_input.BAG)
            or summary["goal_inputs"] or summary["additional_plans"] or config["profile"]["goal"] != "auto"):
        raise ValueError("Not the complete fixed-trajectory October replay")
    references = json.loads(checked(ARCHIVE/"input/first.json", config["input_sha256"]))["paired"]
    index = list(map(json.loads, files["frames.jsonl"].splitlines()))
    events = list(map(json.loads, files["replay.jsonl"].splitlines()))
    nav = [e["result"] for e in events if e["topic"] == "navigation_status"]
    if (len(nav) != 358 or [r["version"] for r in nav if r["ok"]] != [20,21,22]
            or Counter(r["status"] for r in nav) != seal["states"] or nav[22]["changes"] != {"withdrawn":1}
            or nav[22]["why"] != ["obstacle", list(CELL)]):
        raise ValueError("Unexpected approvals or withdrawal")
    for i,(pin,row,ref) in enumerate(zip(index, nav, references, strict=True), 1):
        if (not pin["frame"] == row["version"] == ref["index"] == i
                or not pin["ns"] == row["stamp_ns"] == ref["ns"] == row["map_ns"] == row["plan_ns"]
                or pin["state"] != row["status"] or row["prior_cells"]):
            raise ValueError(f"October event ordering or stamp changed at {i}")
    previous = audit["authorized"][-1]
    loss = previous["next"]["old_geometry"]
    if (previous["frame"] != 22 or previous["next"]["frame"] != 23 or not previous["assessment"]["admissible"]
            or loss["admissible"] or loss["missing"] != {"quality_now":1} or loss["failed_gates"]):
        raise ValueError("The v22 swept support check does not match the v23 refusal")
    return october_input, read_frame, references, index, events, nav, {x["frame"]:x for x in manifest["frames"]}


def visual_config():
    cfg = yaml.safe_load(Path(share("scout_bringup","rviz","scout.rviz")).read_text())
    vis = cfg["Visualization Manager"]
    vis["Views"]["Current"].update({"Target Frame":"map", "X":.34, "Y":-2.57, "Scale":205,
                                    "Name":"October recorded plans"})
    hidden = {"/scout/observed", "/scout/exploration_targets", "/scout/untraversed", "/scout/measured_history"}
    for layer in vis["Displays"]:
        topic = layer.get("Topic",{}).get("Value")
        if topic in hidden:
            layer["Enabled"] = layer["Value"] = False
        elif topic == "/scout/roadmap":
            layer["Topic"]["Value"] = "/scout/route_checks"
            layer["Name"] = "Inspected cell (audit)"
        elif topic == "/scout/path":
            layer["Name"] = "Recorded local path"
            layer["Line Width"] = .024
        elif topic == "/scout/global_path":
            layer["Line Width"] = .047
        elif layer["Name"] == "Scout":
            layer["Length"] = .28
        elif layer["Name"] == "LiDAR":
            layer["Name"] = "Raw October LiDAR"
    vis["Tools"] = [t for t in vis["Tools"] if t["Class"].split("/")[-1]
                    not in ("SetGoal", "SetInitialPose", "PublishPoint")]
    return cfg


def flag(packet, version):
    x,y,r = packet["xy"]
    i,j = 120 + round(x/r) - CELL[0], 120 + round(y/r) - CELL[1]
    if (abs(r-.04) > 1.e-9 or not 0 <= i < 241 or not 0 <= j < 241
            or abs(x+(120-i)*r-CELL[0]*r) > 1.e-8 or abs(y+(120-j)*r-CELL[1]*r) > 1.e-8):
        raise ValueError("Audit cell outside the recorded map")
    flags = {k: bool(packet[k][i,j]) for k in ("me","fresh","ob","hard","v")}
    veto = version == 23
    if (flags != dict(me=not veto, fresh=version == 26, ob=veto, hard=False, v=True)
            or not np.all(np.isfinite(packet["s"][:,i,j]) == (not veto))):
        raise ValueError(f"Audit cell state changed at v{version}")
    return flags


def marker(header, height, veto):
    # The square is the original 4 cm map cell. The leader is an offline pointer.
    x,y = (v*.04 for v in CELL)
    out = MarkerArray()
    for ident, points in enumerate((((-.02,-.02),(.02,-.02),(.02,.02),(-.02,.02),(-.02,-.02)),
                                    ((.02,-.02),(.22,-.22),(.42,-.22)))):
        item = Marker(header=header, ns="review_cell", id=ident, type=Marker.LINE_STRIP, action=Marker.ADD)
        item.scale.x = .012 if ident == 0 else .009
        item.pose.orientation.w = 1.
        item.color.r,item.color.g,item.color.b,item.color.a = (1.,.14,.48,1.) if veto else (.1,.95,1.,1.)
        item.points = [Point(x=x+dx,y=y+dy,z=height+.98) for dx,dy in points]
        out.markers.append(item)
    return out


def annotate(text, row):
    i = row["version"]
    text[0] = text[0].replace("回放 · 无控制", "十月实录 · 无控制")
    if i in (20,21,22):
        text.extend(["白线局部  ·  橙线全局  ·  紫线实录", "青框  ·  核查格有实测支撑"])
    elif i == 23:
        text.extend(["粉框  ·  扫体一格被质量检查否决", "无硬障标记  ·  两条路径均已清空"])
    elif i == 26:
        text.extend(["青框  ·  该格获新测量，支撑恢复", "路径仍为空  ·  当前接入未通过"])
    return text


def frames(check_sample, selected=None):
    wanted = {selected} if selected is not None else set(KEYS)
    if not wanted.issubset(KEYS+EXTRA):
        raise ValueError("Select a verified October archive frame")
    source, read_frame, refs, index, events, nav, cards = context()
    track = []
    with closing(source.frames()) as clouds:
        for i in range(1,max(wanted)+1):
            row,pin,ref = nav[i-1],index[i-1],refs[i-1]
            raw,base,lidar,_,bracket = next(clouds)
            ns = row["stamp_ns"]
            if (bag.time_ns(raw) != ns or sha256(raw.data).hexdigest() != ref["payload_sha256"]
                    or tuple(ref["bracket"]) != bracket or not np.allclose(base[:3,3],ref["base_xyz"],atol=1.e-9,rtol=0)
                    or not np.allclose(lidar[:3,3],ref["lidar_xyz"],atol=1.e-9,rtol=0)):
                raise ValueError(f"Scan, bracket or transform changed at v{i}")
            wire = read_frame(ARCHIVE,pin)
            pose = wire["odom"].pose.pose
            if (json.loads(wire["navigation_status"].data) != row or
                    not np.allclose(bag.matrix(pose.orientation,pose.position),base,atol=1.e-9,rtol=0)
                    or not np.allclose(xytheta(pose),row["measured_pose"][:3],atol=1.e-9,rtol=0)):
                raise ValueError(f"Odometry or status differs at v{i}")
            z = float(base[2,3])
            track.append((xytheta(pose),z))
            if i not in wanted:
                yield i,row,None,{}
                continue
            card = cards[i]
            actions = json.loads(wire["actions"].data)
            hdr = wire["ht"].header
            if (pin["sha256"] != card["cdr_sha256"] or ns != card["ns"] or pin["status_sha256"] != card["status_sha256"]
                    or any(row[k] != v for k,v in actions.items()) or hdr.frame_id != "map"
                    or any(wire[k].header != hdr for k in ("odom","path","global_path"))
                    or any(p.header != hdr for k in ("path","global_path") for p in wire[k].poses)
                    or len(wire["path"].poses) != row["path_poses"] or bool(wire["path"].poses) != row["ok"]
                    or len(wire["global_path"].poses) != (2 if row["ok"] else 0)):
                raise ValueError(f"Wrong archived action or path at v{i}")
            _,tf = odom_tf(hdr,base)
            _,sensor = odom_tf(hdr,lidar)
            sensor.child_frame_id = raw.header.frame_id
            packet = decode_grid(wire["ht"])
            cell = flag(packet,i)
            content = {k:wire[k] for k in ("ht","odom","path","global_path")}
            content.update(goal=stamped(hdr,row["requested_goal"],z+.15),elevation=elevation(hdr,packet))
            for name,msg in content.items():
                sample, = [e for e in events if e.get("stamp_ns") == ns and e["topic"] == name]
                check_sample(msg,sample)
            trajectory = path(hdr,[],z)
            trajectory.poses = [stamped(hdr,p,h+.06) for p,h in track]
            content.update(trajectory=trajectory, points=raw, route_checks=marker(hdr,z,cell["ob"]))
            yield i,row,[tf,sensor],content
