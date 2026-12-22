"""Read only the real inputs of a rosbag2 SQLite recording. No embedded products."""
from pathlib import Path
from collections import deque
import sqlite3
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from rclpy.serialization import deserialize_message


def time_ns(m):
    return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec


def vector(v):
    return np.array([v.x, v.y, v.z], dtype=float)


def matrix(q, p):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    t[:3, 3] = vector(p)
    return t


def xyz(m):
    names = {f.name: f for f in m.fields}
    offsets = [names[k].offset for k in 'xyz']
    if any(names[k].datatype != 7 for k in 'xyz'):
        raise ValueError('float32 XYZ required')
    t = '>f4' if m.is_bigendian else '<f4'
    fields = [np.ndarray((m.height, m.width), dtype=t, buffer=m.data, offset=i,
                         strides=(m.row_step, m.point_step)) for i in offsets]
    return np.stack(fields, -1).reshape(-1, 3).astype(np.float32, copy=False)


def pose_at(lo, hi, ns):
    a, b = time_ns(lo), time_ns(hi)
    if not a <= ns <= b or a == b or b - a > 250000000:
        raise ValueError('no bracketed pose within 250 ms')
    poses = [o.pose.pose for o in [lo, hi]]
    f = (ns - a) / (b - a)
    q = Rotation.from_quat([[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
                            for p in poses])
    t = np.eye(4)
    t[:3, :3] = Slerp([0., 1.], q)(f).as_matrix()
    t[:3, 3] = (1 - f) * vector(poses[0].position) + f * vector(poses[1].position)
    return t


def frames(bag):
    path = Path(bag)
    files = sorted(path.glob('*.db3')) if path.is_dir() else [path]
    if len(files) != 1:
        raise ValueError(f'Expected one SQLite bag file in {path}')
    db = sqlite3.connect(files[0].resolve().as_uri() + '?mode=ro&immutable=1', uri=True)
    static = {}
    queue = deque()
    poses = deque(maxlen=50)
    origin = None
    last_ns = -1
    try:
        topics = dict(db.execute('SELECT id,name FROM topics'))
        ids = [i for i, n in topics.items() if n in ('/rslidar_points','/fixposition/odometry_enu','/tf_static')]
        if len(ids) != 3:
            raise ValueError('Missing rslidar, ENU odometry or TF calibration')
        sql = 'SELECT topic_id,data FROM messages WHERE topic_id IN (?,?,?) ORDER BY timestamp,id'
        for topic_id, data in db.execute(sql, ids):
            name = topics[topic_id]
            if name == '/tf_static':
                for transform in deserialize_message(data, TFMessage).transforms:
                    tr = transform.transform
                    key = transform.header.frame_id, transform.child_frame_id
                    static[key] = matrix(tr.rotation, tr.translation)
            elif name == '/fixposition/odometry_enu':
                msg = deserialize_message(data, Odometry)
                if (msg.header.frame_id, msg.child_frame_id) != ('FP_ENU0', 'FP_POI'):
                    raise ValueError('Unexpected pose frame')
                if not poses or time_ns(msg) > time_ns(poses[-1]):
                    poses.append(msg)
            else:
                cloud = deserialize_message(data, PointCloud2)
                if cloud.header.frame_id != 'rslidar':
                    raise ValueError('Unexpected scan frame')
                queue.append(cloud)
            while queue and len(poses) >= 2 and time_ns(queue[0]) <= time_ns(poses[-1]):
                cloud = queue.popleft()
                ns = time_ns(cloud)
                if ns < time_ns(poses[0]) or ns <= last_ns:
                    continue
                k = next(i for i in range(1,len(poses)) if ns <= time_ns(poses[i]))
                if time_ns(poses[k]) - time_ns(poses[k-1]) > 250000000:
                    continue
                pose = pose_at(poses[k-1], poses[k], ns)
                try:
                    base = pose @ static['FP_POI','base_footprint']
                    mounts = ['base_footprint', 'base_link', 'sensor_kit_base_link', 'rs_helios_link','rslidar']
                    b_lidar = np.linalg.multi_dot([static[p] for p in zip(mounts, mounts[1:])])
                except KeyError:
                    continue
                if origin is None:
                    origin = base[:3, 3].copy()
                base[:3, 3] -= origin
                last_ns = ns
                yield cloud, base, base @ b_lidar, origin, (time_ns(poses[k-1]), time_ns(poses[k]))
    finally:
        db.close()
