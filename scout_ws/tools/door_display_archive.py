"""Read-only Indoor sensor-probe playback. Geometry annotations are for evaluation only."""
from copy import deepcopy
from hashlib import sha256
from math import cos, dist, sin
from pathlib import Path
from zipfile import ZipFile
import json

from geometry_msgs.msg import Point
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from scout_bringup.launch_system import share
from scout_navigation.messages import decode_grid, path, stamped, xytheta
from scout_perception import bag
from scout_perception.messages import elevation, odom_tf

LOCATION = Path(__file__).resolve().parents[1] / "evidence/sim/indoor_door_sensor01/location.json"
FRAMES = (721, 775, 776, 783)


def geometry():
    root = Path(json.loads(LOCATION.read_bytes())["archive"])
    passage = json.loads((root / "passage.json").read_bytes())
    sweep = json.loads((root / "continuous_overlap.json").read_bytes())
    door = sweep["opening"]
    if (sweep["trajectory_sha256"] != sha256((root / "trajectory.jsonl").read_bytes()).hexdigest()
            or passage["trajectory_sha256"] != sweep["trajectory_sha256"]
            or door["x_m"] != passage["entry_x_m"]
            or door["y_m"] != [passage["entry_y_m"], passage["exit_y_m"]]):
        raise ValueError("Door coordinates do not match the scored trajectory")
    body = passage["passage"]["body"]
    return dict(x=door["x_m"], y=door["y_m"], length=body["length_m"], width=body["width_m"])


def visual_config(bounds):
    config = yaml.safe_load(Path(share("scout_bringup", "rviz", "scout.rviz")).read_text())
    vis = config["Visualization Manager"]
    view = vis["Views"]["Current"]
    view.update({"Target Frame": "map", "X": sum(bounds["x"])/2-.54, "Y": bounds["y"][0]+.30,
                 "Scale": 138, "Name": "Indoor archive"})
    for layer in vis["Displays"]:
        topic = layer.get("Topic", {}).get("Value")
        if topic in ("/scout/points", "/scout/observed", "/scout/roadmap", "/scout/exploration_targets"):
            layer["Enabled"] = layer["Value"] = False
        if topic == "/scout/roadmap":
            overlay = deepcopy(layer)
            overlay["Name"] = "Door and body (audit)"
            overlay["Enabled"] = overlay["Value"] = True
            overlay["Topic"]["Value"] = "/scout/door_audit"
        if layer["Name"] == "HT headings":
            for h in layer["Displays"]:
                h["Enabled"] = h["Value"] = h["Color Layer"] == "s6"
        if layer["Name"] == "Scout":
            layer["Length"] = .32
    vis["Displays"].append(overlay)
    return config


def audit_markers(header, pose, bounds):
    """Use a dashed aperture and a solid measured vehicle outline, never a planned connection."""
    out = MarkerArray()
    def line(name, kind, rgb, width):
        item = Marker(header=header, ns=name, id=0, type=kind, action=Marker.ADD)
        item.pose.orientation.w = 1.
        item.scale.x = width
        item.color.r, item.color.g, item.color.b, item.color.a = *rgb, 1.
        out.markers.append(item)
        return item.points
    x, y, yaw = xytheta(pose)
    z = pose.position.z
    cx, cy = bounds["length"]/2, bounds["width"]/2
    body = line("actual_body", Marker.LINE_STRIP, (.17, .82, 1.), .025)
    for a,b in ((cx,cy),(cx,-cy),(-cx,-cy),(-cx,cy),(cx,cy)):
        body.append(Point(x=x+a*cos(yaw)-b*sin(yaw), y=y+a*sin(yaw)+b*cos(yaw), z=z+.88))
    arrow = line("measured_heading", Marker.LINE_STRIP, (.17, .82, 1.), .035)
    for a,b in ((cx-.10,.11),(cx,0.),(cx-.10,-.11)):
        arrow.append(Point(x=x+a*cos(yaw)-b*sin(yaw), y=y+a*sin(yaw)+b*cos(yaw), z=z+.88))
    door = line("evaluation_only", Marker.LINE_LIST, (1., .83, .26), .021)
    l,r = bounds["x"]
    u,v = bounds["y"]
    for a,b,c,d in ((l,u,r,u),(l,v,r,v),(l,u,l,v),(r,u,r,v)):
        for j in range(10):
            for fraction in (j/10,(j+.58)/10):
                door.append(Point(x=a+(c-a)*fraction, y=b+(d-b)*fraction, z=z+.82))
    return out


def caption(row, bounds):
    x,y = row["measured_pose"][:2]
    if bounds["x"][0] < x < bounds["x"][1] and bounds["y"][0] < y < bounds["y"][1]:
        state = f"车心进入 {(y-bounds['y'][0])*100:.2f} cm"
    else:
        state = "车心在开口外"
    return ["离线评价  ·  蓝框车身  ·  黄虚线开口", state]


def frames(bounds, check_sample):
    root = Path(json.loads(LOCATION.read_bytes())["archive"])
    def load(file):
        return json.loads((root / file).read_bytes())
    observed, reviewed = load("rejection_cdr.json"), load("wire_review.json")
    pairs, commands = root / "rejection_cdr.zip", root / "wire.zip"
    if (observed["count"] != 783 or reviewed["matched_both"] != 783 or not reviewed["all_executor_receipts_matched"]
            or not reviewed["complete_tail"] or sha256(commands.read_bytes()).hexdigest() != reviewed["wire_zip_sha256"]
            or sha256((root/"wire_index.json").read_bytes()).hexdigest() != reviewed["index_sha256"]
            or sha256((root/"audit.jsonl").read_bytes()).hexdigest() != load("passage.json")["audit_sha256"]):
        raise ValueError("Incomplete sensor probe archive")
    h = sha256()
    with pairs.open("rb") as stream:
        for data in iter(lambda: stream.read(1024*1024), b""):
            h.update(data)
    if h.hexdigest() != observed["sha256"]:
        raise ValueError("Changed sensor observation pairs")
    index = load("wire_index.json")
    audit = {}
    for e in map(json.loads,(root/"audit.jsonl").read_text().splitlines()):
        key = e["topic"]
        if key not in ("odom","ht","path","global_path","goal","elevation","navigation_status"):
            continue
        row = e["result"] if key == "navigation_status" else e
        k = (key,row["stamp_ns"])
        if k in audit:
            raise ValueError("Duplicated audit sample")
        audit[k] = row
    def read(archive, pin, kind):
        data = archive.read(pin["name"])
        if sha256(data).hexdigest() != pin["sha256"]:
            raise ValueError("Changed " + pin["name"])
        return deserialize_message(data,kind)
    track = []
    with ZipFile(pairs) as sensors, ZipFile(commands) as wire:
        for i in range(1,784):
            stamp = i*100_000_000
            row = audit["navigation_status",stamp]
            pin = index[str(stamp)]
            od = read(sensors, observed["frames"][str(stamp)]["/scout/odom"], Odometry)
            status = read(wire, pin["navigation_status"], String)
            pose, hdr = od.pose.pose, od.header
            if (row["version"]!=i or not pin["navigation_status"]["matches_executor"]
                    or json.loads(status.data)!=row or bag.time_ns(od)!=stamp or hdr.frame_id!="map"
                    or dist(row["measured_pose"][:3],xytheta(pose))>1.e-7):
                raise ValueError(f"Wire/odometry mismatch at {i}")
            track.append(xytheta(pose))
            if i not in FRAMES:
                yield i,row,None,{}
                continue
            ht = read(sensors,observed["frames"][str(stamp)]["/scout/ht"],GridMap)
            route = read(wire,pin["path"],RosPath)
            if (len(route.poses)!=row["path_poses"] or bool(route.poses)!=row["ok"]
                    or any(p.header!=hdr for p in route.poses) or route.header!=hdr or ht.header!=hdr):
                raise ValueError(f"Unmatched path or HT at {i}")
            global_row = audit["global_path",stamp]
            if global_row["poses"] not in (0,2):
                raise ValueError("Only complete two-pose or empty global routes can be shown")
            hops = [(*global_row[k][:2],global_row[k+"_yaw"]) for k in ("start","end")] if global_row["poses"] else []
            z = pose.position.z
            content = dict(ht=ht,odom=od,path=route,goal=stamped(hdr,row["requested_goal"],z+.15),
                           global_path=path(hdr,hops,z+.16),elevation=elevation(hdr,decode_grid(ht)))
            for name,msg in content.items():
                check_sample(msg, audit[name,stamp])
            _,tf = odom_tf(hdr,bag.matrix(pose.orientation,pose.position))
            content.update(trajectory=path(hdr,track,z+.06),door_audit=audit_markers(hdr,pose,bounds))
            yield i,row,[tf],content
