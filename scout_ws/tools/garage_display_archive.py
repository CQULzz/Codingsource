"""Use archived Garage observations for read-only RViz checks, without starting the adapter."""
from pathlib import Path
from hashlib import sha256
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from copy import deepcopy
import gzip
import json
import os
import runpy
import xml.etree.ElementTree as ET

from geometry_msgs.msg import PoseStamped
from rclpy.serialization import deserialize_message
from scout_bringup.garage import garage_view
from scout_navigation.messages import decode_grid, stamped
from scout_perception import bag
from scout_perception.messages import elevation, odom_tf

WS = Path(__file__).resolve().parents[1]
GARAGE = WS / "experiments/garage"
EVIDENCE = WS / "evidence/garage"


def visual_config(grade, overhead):
    data = garage_view(grade)
    visual = data["Visualization Manager"]
    if overhead:
        visual["Views"]["Current"] = next(x for x in visual["Views"]["Saved"] if x["Name"] == "Garage overhead")
    # The archive has only a summary of the global route. Do not draw a line
    # from its endpoints or infer which intermediate waypoint was active.
    for layer in visual["Displays"]:
        if layer.get("Topic", {}).get("Value") in (
                "/scout/roadmap", "/scout/selected_leg", "/scout/global_path", "/scout/exploration_targets"):
            layer["Enabled"] = layer["Value"] = False
    return data


def scout_parts():
    root = Path(os.getenv("SCOUT_ASSETS", "/mnt/data/lzz/Scout_project/home/lzz"))
    assets = root / "Documents/Codex/2026-12-13/a-b-top1-top6-3/work"
    world = assets / "night_1215/env/qcap_in_q2/scenario/scout.world"
    urdf = assets / "scout_review/scout_urdf/scout_sensor_rack_local.urdf"
    ref = json.loads((EVIDENCE / "main_entry_20261219_011246/run.json").read_text())["assets_sha256"]
    def check(source, key):
        if sha256(source.read_bytes()).hexdigest() != ref[key]:
            raise ValueError("Changed display asset " + key)
    check(world, "scout_world")
    check(urdf, "vehicle_urdf")
    tree = ET.parse(world)
    for uri in tree.findall(".//model[@name='scout_lab']/link/visual/geometry/mesh/uri"):
        mesh = urdf.parent / "meshes" / Path(uri.text).name
        check(mesh, "mesh/" + mesh.name)
        uri.text = mesh.resolve(strict=True).as_uri()
    return runpy.run_path(str(GARAGE / "garage.launch.py"))["visual_manifest"](tree, urdf)


class Buffer:
    """Collect just the selected frames in memory from the normal vehicle publisher."""
    def __init__(self):
        self.messages = {}

    def create_publisher(self, kind, topic, qos):
        if topic not in ("/scout/garage/trajectory", "/scout/garage/vehicle"):
            raise ValueError(topic)
        return SimpleNamespace(publish=lambda msg: self.messages.update({topic.removeprefix("/scout/"): msg}))


def frames(grade, check_sample):
    protocol = EVIDENCE / "ingress_protocol_01"
    folder = protocol / (grade + "_capture")
    run = EVIDENCE / ("grade10_" + grade + "_ingress_01")
    capture = runpy.run_path(str(GARAGE / "capture_ingress.py"))
    report = capture["verify"](folder, run)
    if report != json.loads((protocol / (grade + "_cdr.json")).read_text()):
        raise ValueError("Garage CDR verification no longer matches the archived result")
    types = capture["interfaces"]()
    rows = {}
    for record in map(json.loads, (run / "navigation.jsonl").read_text().splitlines()):
        key = record["topic"]
        if key in ("odom", "goal", "navigation_status", "elevation"):
            row = record["result"] if key == "navigation_status" else record
            stamp = row["stamp_ns"]
            if (key, stamp) in rows:
                raise ValueError("Duplicate archived sample")
            rows[key, stamp] = row
    cache = Buffer()
    with TemporaryDirectory() as tmp:
        manifest = Path(tmp) / "visuals.json"
        manifest.write_text(json.dumps(scout_parts()))
        display = runpy.run_path(str(GARAGE / "display.py"))["VehicleDisplay"](cache, manifest)
    for i in range(1, 174):
        t = i * 100_000_000
        source, row = rows["odom", t], rows["navigation_status", t]
        if row["version"] != i or source["frame"] != "map":
            raise ValueError("Missing or disordered Garage odometry")
        if i not in (168, 169, 170, 173):
            item = PoseStamped()
            item.header.stamp.sec, item.header.stamp.nanosec = divmod(t, 10**9)
            item.header.frame_id = source["frame"]
            q, p = item.pose.orientation, item.pose.position
            p.x, p.y, p.z = source["xyz"]
            q.x, q.y, q.z, q.w = source["xyzw"]
            display.trace.poses.append(item)
            yield i, row, None, {}
            continue
        def raw(name):
            data = gzip.decompress((folder / capture["filename"](i, name, 1)).read_bytes())
            return deserialize_message(data, types[name])
        content = {k: raw(k) for k in ("ht", "path", "odom")}
        if json.loads(raw("navigation_status").data) != row:
            raise ValueError("Changed Garage decision")
        od = content["odom"]
        check_sample(od, source)
        pose = od.pose.pose
        matrix = bag.matrix(pose.orientation, pose.position)
        display.publish(od, matrix[:3, :3])
        content.update(deepcopy(cache.messages))
        if len(content["garage/trajectory"].poses) != i or len(content["garage/vehicle"].markers) != 13:
            raise ValueError("Incomplete Garage display")
        _, tf = odom_tf(od.header, matrix)
        content["goal"] = stamped(od.header, row["requested_goal"], pose.position.z+.15)
        content["elevation"] = elevation(od.header, decode_grid(content["ht"]))
        for name in ("goal", "elevation"):
            check_sample(content[name], rows[name, t])
        yield i, row, [tf], content
