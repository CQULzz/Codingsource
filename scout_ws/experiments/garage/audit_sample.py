#!/usr/bin/env python3
"""Check all emitted, missing and returned beams in the small Garage sample bags.

This is an offline geometric audit of an initial stationary scan and piecewise constant-rate
translations on one plane. It never initializes ROS middleware, CUDA or HT.
"""
import argparse
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import runpy
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry

from audit_pose import GARAGE, GARAGE_HASH, TICK, load_mesh, read_poses, rotation
from audit_beams import SPATIAL, TABLE_HASH, calibration

HIT = np.dtype([('xyz', '<f4', 3), ('id', '<u4'), ('off', '<u4'),
                ('o', '<f4', 3), ('range', '<f8')])
NAMES = ('x', 'y', 'z', 'beam_id', 'offset_ns', 'origin_x', 'origin_y', 'origin_z', 'range')


def require(valid, message):
    if not valid:
        raise ValueError(message)


def check(directory, mesh):
    path = directory / 'sample/sample_0.db3'
    raw = (directory / 'trajectory.jsonl').read_bytes()
    poses, stamps = read_poses(raw)
    rows = [json.loads(line) for line in raw.splitlines()]
    require(stamps[0] == TICK and rows[0]['signed_m'] == rows[0]['turn_rad'] == 0., 'expected a stationary first frame')
    data = {}
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as conn:
        require(conn.execute('pragma quick_check').fetchall() == [('ok',)], 'SQLite check failed')
        for topic, ts, blob in conn.execute('SELECT t.name, m.timestamp, m.data FROM messages m '
                                           'JOIN topics t ON t.id=m.topic_id'):
            typ = {'/scout/points': PointCloud2, '/scout/odom': Odometry}[topic]
            msg = deserialize_message(blob, typ)
            require((ts, topic) not in data and msg.header.frame_id == 'map' and
                    ts == msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec, 'invalid sample clock or frame')
            data[ts, topic] = msg
    require(len(data) >= 4 and len(data) % 2 == 0, 'expected paired odometry and laser messages')
    n = len(data) // 2
    require(n <= len(rows), 'not enough measured poses for the whole bag')
    table, _ = calibration()
    f = table['off'].astype(float)[:, None] / TICK
    shift = np.r_[poses[0, :2], 0.]
    frames = []
    for index, (end, ts, row) in enumerate(zip(poses[:n], stamps[:n], rows[:n], strict=True)):
        start = poses[max(0, index-1)]
        r = rotation(end)
        require(np.max(abs(rotation(start)-r)) < 1.e-8, 'sample is not a constant-attitude run')
        od, cloud = data[ts, '/scout/odom'], data[ts, '/scout/points']
        q, p = od.pose.pose.orientation, od.pose.pose.position
        quat = np.array([q.x, q.y, q.z, q.w])
        require(od.child_frame_id == 'base_footprint' and abs(np.linalg.norm(quat)-1.) < 1e-8 and
                np.max(abs(Rotation.from_quat(quat).as_matrix()-r)) < 1.e-8 and
                np.linalg.norm(np.array([p.x, p.y, p.z])+shift-end[:3]) < 1.e-8, 'odom differs from entity')
        fields = [(a.name, a.offset, a.datatype, a.count) for a in cloud.fields]
        require(fields == [(n, i*4, 6 if i in (3, 4) else 8 if i == 8 else 7, 1)
                           for i, n in enumerate(NAMES)], 'unexpected field layout')
        require(cloud.height == 1 and not cloud.is_bigendian and cloud.point_step == 40 and
                cloud.row_step == len(cloud.data) == cloud.width * 40 and
                sha256(cloud.data).hexdigest() == row['cloud_sha256'], 'invalid or altered cloud')
        hits = np.frombuffer(cloud.data, HIT)
        # DAE stays in its original coordinates here. The runtime raycaster
        # translates the world before loading the collision vertices instead.
        origins = start[:3] + f*(end[:3]-start[:3]) + table['o'] @ r.T
        directions = table['d'] @ r.T
        ranges, _ = mesh.cast(origins, directions, 0., 15.)
        valid = np.isfinite(ranges) & (ranges >= .2)
        expected = table[valid]
        require(np.array_equal(hits['id'], expected['id']) and
                np.array_equal(hits['off'], expected['off']), 'unexpected return, omission, order or time')
        dr = float(np.max(abs(ranges[valid]-hits['range'])))
        do = float(np.linalg.norm(origins[valid]-shift-hits['o'], axis=1).max())
        xyz = origins[valid]-shift+directions[valid]*ranges[valid, None]
        dp = float(np.linalg.norm(xyz-hits['xyz'], axis=1).max())
        frames.append(dict(stamp_ns=ts, emitted=len(table), hits=len(hits), nonreturns=int((~valid).sum()),
                           max_range_error_m=dr, max_origin_error_m=do, max_endpoint_error_m=dp,
                           ok=dr <= 1e-6 and max(do,dp) <= 2e-6))
    return dict(ok=all(v['ok'] for v in frames), mesh_sha256=GARAGE_HASH, table_sha256=TABLE_HASH,
                db3_sha256=sha256(path.read_bytes()).hexdigest(), trajectory_sha256=sha256(raw).hexdigest(),
                frames=frames, scope='All calibrated rays including omissions. Static and constant-speed '
                'translation only. Native DAE and archived CPU BVH, independent of Gazebo mesh loading '
                'and CUDA execution. CPU and GPU share the legacy triangle intersection convention.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sample_dir', type=Path, help='Directory containing trajectory.jsonl and sample/')
    args = parser.parse_args()
    scene = runpy.run_path(str(SPATIAL / '__init__.py'))['Mesh'](load_mesh(GARAGE))
    try:
        result = check(args.sample_dir, scene)
        print(json.dumps(result, indent=2, allow_nan=False))
        raise SystemExit(0 if result['ok'] else 1)
    finally:
        scene.close()
