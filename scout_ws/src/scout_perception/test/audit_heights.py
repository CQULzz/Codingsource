"""Post-run comparison of raw ray height bands, published HT masks and flat-world limits.

This script cannot initialize a ROS node, feed a planner or infer collision-free motion.
The audit dimensions match scout_sim/scripts/check_sweep.py, not an alternative mapper.
"""
import argparse
from collections import Counter
from contextlib import closing
from hashlib import sha256
import json
from math import atan, degrees, hypot, sin, cos
from pathlib import Path
import sqlite3

import numpy as np
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from scout_navigation.messages import stamp_ns, decode_grid
from scout_perception.bag import xyz
from audit_sweeps import messages, require, TICK, PRIOR


def bands(db):
    stat = {key: Counter() for key in ('hard_rule', 'low_positive', 'near_drop', 'upper_body')}
    examples = {}
    # Compare cell centres and preserve counts with repeated returns separately.
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as conn:
        points = messages(conn, 'points', PointCloud2)
        odom = messages(conn, 'odom', Odometry)
        count = 0
        for count, grid in enumerate(messages(conn, 'ht', GridMap), 1):
            lidar, pose = next(points), next(odom)
            ns = stamp_ns(grid.header)
            require(ns == count*TICK == stamp_ns(lidar.header) == stamp_ns(pose.header), ('tick', count))
            require(grid.header.frame_id == lidar.header.frame_id == pose.header.frame_id == 'map', 'frame')
            p, world = decode_grid(grid), xyz(lidar)
            dz = world[:, 2]-pose.pose.pose.position.z
            ij = np.floor(world[:, :2].astype('d')*25+.5).astype(int)
            offset = np.rint(np.array(p['xy'][:2])*25).astype(int)+120
            idx = offset-ij
            valid = ((idx >= 0) & (idx < 241)).all(axis=1)
            for key, mask in (
                ('hard_rule', (dz < -.04) | ((dz > .04) & (dz < .885))),
                ('low_positive', (dz >= .005) & (dz <= .04)),
                ('near_drop', (dz >= -.04) & (dz < -.02)),
                ('upper_body', (dz >= .885) & (dz <= 1.)),
            ):
                hits = idx[valid & mask]
                if not len(hits):
                    continue
                unique, first = np.unique(hits[:, 0]*241+hits[:, 1], return_index=True)
                coords = np.unravel_index(unique, (241, 241))
                me, ob, hard = (p[k][coords] for k in ('me','ob','hard'))
                stat[key].update(returns=len(hits), cell_ticks=len(unique), measured=int(me.sum()),
                                 veto=int(ob.sum()), hard=int(hard.sum()), unknown=int((~me & ~ob).sum()))
                for kind, selected in [('measured', me), ('unknown', ~me & ~ob)]:
                    if selected.any() and key+'_'+kind not in examples:
                        index = np.flatnonzero(valid & mask)[first[np.flatnonzero(selected)[0]]]
                        examples[key+'_'+kind] = dict(frame=count, ij=ij[index].tolist(), dz=float(dz[index]))
        require(count and 'returns' in stat['hard_rule'], 'no paired raw LiDAR and HT frames')
        tail = [(stamp_ns(v.header), stamp_ns(w.header)) for v, w in zip(points, odom, strict=True)]
        require(tail in ([], [((count+1)*TICK, (count+1)*TICK)]), ('unmatched raw tail', tail))
    return dict(db=str(db), frames=count, unpaired_tail=len(tail), bands=stat, examples=examples)


def inspect_examples(report, mesh_file):
    """Look up archive history and scene geometry after the run, never as planning input."""
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'scout_sim/scripts'))
    from check_sweep import cell_geometry

    db = Path(report['db'])
    mesh = mesh_file.read_bytes()
    sweep = json.loads((db.parents[1]/'sweep.json').read_text())
    require(sha256(mesh).hexdigest() == sweep['mesh_sha256'], 'scene mesh differs from sweep audit')
    tri = np.frombuffer(mesh, dtype='<f8').reshape(-1, 3, 3)
    examples = [dict(reason=key, **entry, hard_at=[], measured_at=[], scored_at=[])
                for key, entry in report['examples'].items()]
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as conn:
        for n, grid in enumerate(messages(conn, 'ht', GridMap), 1):
            p = decode_grid(grid)
            for example in examples:
                a, b = [120+round(c/.04)-k for c,k in zip(p['xy'], example['ij'])]
                if not (0 <= a < 241 and 0 <= b < 241):
                    continue
                if p['hard'][a, b]:
                    example['hard_at'].append(n)
                if p['me'][a, b]:
                    example['measured_at'].append(n)
                if np.isfinite(p['s'][0, a, b]):
                    example['scored_at'].append(n)
                if n == example['frame']:
                    example['fresh'] = bool(p['fresh'][a, b])
                    example['valid'] = bool(p['v'][a, b])
        for n, msg in enumerate(messages(conn, 'odom', Odometry), 1):
            for example in examples:
                if n == example['frame']:
                    example['geometry'] = cell_geometry(tri, example['ij'], msg.pose.pose.position.z)
                    example['in_prior'] = tuple(example['ij']) in PRIOR
    return examples


def spatial_summary(folder):
    """Match the mesh sweep result to its trace. Inspect centre and outer body separately."""
    trace = folder/'trajectory.jsonl'
    rows = [json.loads(x) for x in trace.read_text().splitlines()]
    report = json.loads((folder/'sweep.json').read_text())
    require(sha256(trace.read_bytes()).hexdigest() == report['trajectory_sha256'], 'stale sweep audit')
    require(report['poses'] == len(rows) and all(r['stamp_ns'] == i*TICK for i,r in enumerate(rows, 1)),
            'trajectory mismatch')
    require(all(abs(r['z']-rows[0]['z']) < 1.e-6 for r in rows), 'non-planar base height')
    length = report['envelope']['length_m']
    width = report['envelope']['width_m']
    nearest = []
    for r in rows:
        x, y, t = r['x'], r['y'], r['yaw']
        a, b = abs(x*cos(t)+y*sin(t)), abs(y*cos(t)-x*sin(t))
        nearest.append(hypot(max(0., a-length/2), max(0., b-width/2)))
    return dict(run=folder.name, base_z=rows[0]['z'], poses=len(rows), distance_m=report['distance_m'],
                fully_outside_poses=sum(d>3+1.e-9 for d in nearest), largest_min_radius_m=max(nearest),
                mesh_sha256=report['mesh_sha256'], trajectory_sha256=report['trajectory_sha256'],
                ground=report['ground'], envelope=report['envelope'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--db', type=Path, action='append', default=[])
    parser.add_argument('--run', type=Path, action='append', default=[])
    parser.add_argument('--mesh', type=Path, help='Diagnose examples from one --db using archived Gazebo mesh')
    args = parser.parse_args()
    raw = [bands(db) for db in args.db]
    if args.mesh:
        require(len(raw) == 1, 'mesh must be bound to exactly one archive')
        raw[0]['history'] = inspect_examples(raw[0], args.mesh)
    print(json.dumps(dict(raw=raw, sweeps=[spatial_summary(f) for f in args.run],
                          constant_slope_degrees_at_4cm={str(d):degrees(atan(.04/d)) for d in (.485,1.,3.)}),
                     indent=2, allow_nan=False))
