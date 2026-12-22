"""Pinned real-recording readers for the installed perception package.

The September reader keeps the historical ``bag.frames`` implementation. The
October reader is deliberately separate because its recording contains its own
URDF and static TF chain. It never imports test helpers or archived products.
"""
from collections import deque
from contextlib import closing
from hashlib import sha256
from pathlib import Path
import json
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rclpy.serialization import deserialize_message

from . import bag
from .runtime import BAG, RAW


OCTOBER_BAG = RAW / "Documents/Codex/2026-12-13/a-b-top1-top6-3" / "work/scout_review/oct_motion_v1" / "rosbag2_2026_10_28-17_00_43"
OCTOBER_METADATA_SHA256 = "8d27088c649999fee007f2c3f17d254ce01194a7fdd1d28f2437d52e51ddf464"
OCTOBER_DB_SHA256 = "8fac896f53e448c14205160e2d3772ce29e354516dbc048129fce3b693f8d7e7"
OCTOBER_FRAMES = 358
OCTOBER_ODOMETRY = 377

_OCTOBER_TOPICS = {
    "/tf_static": TFMessage,
    "/robot_description": String,
    "/fixposition/odometry_enu": Odometry,
    "/rslidar_points": PointCloud2,
}
_OCTOBER_VERIFIED = {}
_WHEELS = ("front_left_wheel_link", "front_right_wheel_link",
           "rear_left_wheel_link", "rear_right_wheel_link")
_CHASSIS = "scout_chassis_link"
_KIT = "sensor_kit_base_link"


def digest(path):
    """Return a streaming SHA-256 for a recording member."""
    result = sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(2 ** 20), b""):
            result.update(chunk)
    return result.hexdigest()


def _require(condition, detail):
    if not condition:
        raise ValueError(detail)


def _static_matrix(origin):
    values = lambda name: list(map(float, origin.get(name, "0 0 0").split()))
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", values("rpy")).as_matrix()
    result[:3, 3] = values("xyz")
    return result


def _sensor_model(description, transforms):
    """Build October's foot and LiDAR transforms from its own URDF and TF."""
    from xml.etree import ElementTree

    robot = ElementTree.fromstring(description)
    joints = {}
    for joint in robot.findall("joint"):
        _require(joint.get("type") == "fixed", "non-fixed URDF joint")
        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")
        pair = parent, child
        _require(pair not in joints and pair in transforms, "missing or repeated fixed edge")
        joints[pair] = _static_matrix(joint.find("origin"))
        _require(np.allclose(joints[pair], transforms[pair], atol=1e-10, rtol=0),
                 "URDF / TF mismatch")
    _require(len(joints) == 16 and set(transforms) == set(joints) | {("map", "viewer")},
             "different October static rig")
    _require(len(set(child for parent, child in joints)) == len(joints),
             "multiple static parents")
    links = {link.get("name"): link for link in robot.findall("link")}
    bottoms = []
    for wheel in _WHEELS:
        collisions = links[wheel].findall("collision")
        _require(len(collisions) == 1, "wheel collision missing or repeated")
        collision = collisions[0]
        transform = transforms[_CHASSIS, wheel] @ _static_matrix(collision.find("origin"))
        radius = float(collision.find("geometry/cylinder").get("radius"))
        _require(abs(transform[2, 2]) < 1e-9 and radius > 0, "invalid wheel geometry")
        bottoms.append(transform[:3, 3] - np.array([0., 0., radius]))
    bottom = np.asarray(bottoms)
    mean = bottom.mean(0)
    _require(np.ptp(bottom[:, 2]) < 1e-9 and np.max(abs(mean[:2])) < 1e-9,
             "asymmetric ground reference")
    _require((bottom[:2, 0] > 0).all() and (bottom[2:, 0] < 0).all() and
             (bottom[::2, 1] > 0).all() and (bottom[1::2, 1] < 0).all(),
             "unexpected wheel arrangement")
    foot = np.eye(4)
    foot[:3, 3] = mean
    base_from_foot = transforms["base_link", _CHASSIS] @ foot
    _require(np.allclose(base_from_foot[:3, :3], np.eye(3), atol=1e-10, rtol=0) and
             abs(base_from_foot[2, 3]) < 1e-9 and abs(base_from_foot[1, 3]) < 1e-9,
             "ground reference inconsistent with base")
    chassis_poi = (transforms[_CHASSIS, _KIT] @ transforms[_KIT, "fixposition_link"] @
                   transforms["fixposition_link", "FP_POI"])
    kit_lidar = transforms[_KIT, "rs_helios_link"] @ transforms["rs_helios_link", "rslidar"]
    chassis_lidar = transforms[_CHASSIS, _KIT] @ kit_lidar
    poi_foot = np.linalg.inv(chassis_poi) @ foot
    foot_lidar = np.linalg.inv(foot) @ chassis_lidar
    poi_lidar = np.linalg.inv(transforms[_KIT, "fixposition_link"] @
                              transforms["fixposition_link", "FP_POI"]) @ kit_lidar
    _require(np.allclose(poi_foot @ foot_lidar, poi_lidar, atol=1e-10, rtol=0),
             "October rigid chain does not close")
    return poi_foot, foot_lidar


def _verify_october_bag(path):
    path = Path(path)
    _require(path.name == OCTOBER_BAG.name, "recording:=october requires the October bag")
    cache_key = str(path.resolve())
    cached = _OCTOBER_VERIFIED.get(cache_key)
    if cached is not None:
        return Path(cached)
    metadata = path / "metadata.yaml"
    _require(digest(metadata) == OCTOBER_METADATA_SHA256, "October metadata SHA mismatch")
    db_files = sorted(path.glob("*.db3"))
    _require(len(db_files) == 1 and digest(db_files[0]) == OCTOBER_DB_SHA256,
             "October db3 SHA mismatch")
    _OCTOBER_VERIFIED[cache_key] = str(db_files[0])
    return db_files[0]


def _october_frames(path):
    db_file = _verify_october_bag(path)
    poses = deque(maxlen=50)
    scans = deque()
    transforms = {}
    description = None
    calibration = None
    origin = None
    last_ns = -1
    yielded = 0
    counts = {key: 0 for key in _OCTOBER_TOPICS}
    db = sqlite3.connect(db_file.resolve().as_uri() + "?mode=ro&immutable=1", uri=True)
    with closing(db):
        db.execute("PRAGMA query_only=ON")
        topic_rows = db.execute("SELECT id,name,type,serialization_format FROM topics").fetchall()
        topics = {}
        for ident, name, message_type, fmt in topic_rows:
            expected = _OCTOBER_TOPICS.get(name)
            if expected is None:
                continue
            expected_type = expected.__module__.split(".")[0] + "/msg/" + expected.__name__
            _require(fmt == "cdr" and message_type == expected_type, "October topic type mismatch")
            topics[ident] = name
        _require(set(topics.values()) == set(_OCTOBER_TOPICS), "missing October input topic")
        ids = tuple(topics)
        query = ("SELECT timestamp,topic_id,data FROM messages WHERE topic_id IN (?,?,?,?) "
                 "ORDER BY timestamp,id")
        for arrival, topic_id, raw in db.execute(query, ids):
            name = topics[topic_id]
            message = deserialize_message(raw, _OCTOBER_TOPICS[name])
            counts[name] += 1
            if name == "/tf_static":
                _require(calibration is None, "new static data after October calibration")
                for transform in message.transforms:
                    key = transform.header.frame_id, transform.child_frame_id
                    _require(key not in transforms, "duplicate October static edge")
                    transforms[key] = bag.matrix(transform.transform.rotation,
                                                 transform.transform.translation)
            elif name == "/robot_description":
                _require(description is None, "new October URDF")
                description = message.data
            elif name == "/fixposition/odometry_enu":
                _require((message.header.frame_id, message.child_frame_id) ==
                         ("FP_ENU0", "FP_POI"), "October odometry frame mismatch")
                stamp = bag.time_ns(message)
                _require(not poses or stamp > bag.time_ns(poses[-1]),
                         "October ENU timestamps are unordered")
                poses.append(message)
            else:
                _require(message.header.frame_id == "rslidar", "October LiDAR frame mismatch")
                stamp = bag.time_ns(message)
                _require(stamp > last_ns, "October point-cloud timestamps are unordered")
                scans.append((message, arrival))
            if calibration is None and description and transforms:
                calibration = _sensor_model(description, transforms)
            while scans and len(poses) >= 2 and bag.time_ns(scans[0][0]) <= bag.time_ns(poses[-1]):
                scan, scan_arrival = scans.popleft()
                stamp = bag.time_ns(scan)
                _require(bag.time_ns(poses[0]) <= stamp, "unbracketed October point cloud")
                index = next(i for i in range(1, len(poses))
                             if bag.time_ns(poses[i]) >= stamp)
                lo, hi = poses[index - 1], poses[index]
                bracket = bag.time_ns(lo), bag.time_ns(hi)
                base = bag.pose_at(lo, hi, stamp) @ calibration[0]
                if origin is None:
                    origin = base[:3, 3].copy()
                base[:3, 3] -= origin
                lidar = base @ calibration[1]
                _require(np.isfinite(base).all() and np.isfinite(lidar).all(),
                         "nonfinite October pose")
                last_ns = stamp
                yielded += 1
                yield scan, base, lidar, origin.copy(), bracket
    _require(yielded == OCTOBER_FRAMES and
             counts["/fixposition/odometry_enu"] == OCTOBER_ODOMETRY and
             counts["/rslidar_points"] == OCTOBER_FRAMES and len(scans) == 0,
             "October input horizon changed")


def resolve(recording):
    """Resolve a recording name without changing the September default."""
    if recording == "september":
        return dict(name=recording, bag=BAG, frames=bag.frames)
    if recording == "october":
        return dict(name=recording, bag=OCTOBER_BAG, frames=_october_frames)
    raise ValueError("recording must be september or october")


def validate(recording, path):
    """Validate a selected bag and return its normalized path string."""
    spec = resolve(recording)
    selected = Path(path).expanduser()
    if recording == "october":
        _verify_october_bag(selected)
    else:
        _require(selected.is_dir(), "September bag directory is missing")
    return str(selected)


def frames(recording, path):
    """Yield the installed reader's registered scan tuple for ``recording``."""
    spec = resolve(recording)
    if recording == "september":
        return spec["frames"](path)
    return spec["frames"](path)
