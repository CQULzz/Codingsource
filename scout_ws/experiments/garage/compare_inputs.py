#!/usr/bin/env python3
"""Compare the first navigation trial's actual inputs with a short recapture."""
import argparse
from contextlib import closing
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sqlite3

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2


def records(root, name):
    return [json.loads(s) for s in (root / (name + '.jsonl')).read_text().splitlines()]


def require(valid, message):
    if not valid:
        raise ValueError(message)


def compare(first, second):
    before, after = [records(path, 'trajectory') for path in (first, second)]
    status = [[r['result'] for r in records(path, 'navigation') if r['topic'] == 'navigation_status']
              for path in (first, second)]
    grid = {r['stamp_ns']: r for r in records(second, 'navigation') if r['topic'] == 'ht'}
    keys = ['stamp_ns', 'points', 'cloud_sha256', 'odom_xyz', 'odom_xyzw', 'signed_m',
            'turn_rad', 'nav_ack_ns', 'source_plan_ns', 'source_version']
    path = second / 'sample/sample_0.db3'
    n = len(after)
    require(n >= 18 and len(before) >= n and len(status[1]) == n, 'invalid recapture length')
    mismatches = [(i+1, k) for i, row in enumerate(after) for k in keys if row[k] != before[i][k]]
    require(not mismatches, f'input mismatch {mismatches[:5]}')
    for i in range(n):
        require(all(status[0][i][k] == status[1][i][k] for k in ('stamp_ns', 'ok', 'status', 'why')),
                f'changed planning decision at frame {i+1}')
    with closing(sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as db:
        require(db.execute('pragma quick_check').fetchall() == [('ok',)], 'SQLite consistency')
        count = 0
        for k, (name, ts, blob) in enumerate(db.execute(
                'SELECT t.name,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id '
                'ORDER BY m.timestamp,m.id')):
            row = after[k//2]
            require(ts == row['stamp_ns'] and name == ('/scout/odom', '/scout/points')[k%2],
                    'missing or unpaired message')
            msg = deserialize_message(blob, (Odometry, PointCloud2)[k%2])
            require(msg.header.frame_id == 'map' and ts == msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                    'bag frame or stamp mismatch')
            if k%2:
                require(sha256(msg.data).hexdigest() == row['cloud_sha256'] and msg.width == row['points'],
                        'bag payload differs from run')
            else:
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                require(msg.child_frame_id == 'base_footprint' and [p.x,p.y,p.z] == row['odom_xyz']
                        and [q.x,q.y,q.z,q.w] == row['odom_xyzw'], 'bag odometry mismatch')
            count += 1
        require(count == 2*n, 'incomplete sample')
    details = []
    for f in sorted(second.glob('cell_*.npz')):
        with np.load(f) as a:
            ns = int(a['stamp_ns'])
            row = grid[ns]
            item = dict(stamp_ns=ns, ht_sha256=row['ht_sha256'])
            cdr = second / f'ht_{ns}.cdr.gz'
            if cdr.exists():
                raw = gzip.decompress(cdr.read_bytes())
                require(sha256(raw).hexdigest() == row['ht_sha256'], 'HT digest mismatch')
                grid_msg = deserialize_message(raw, GridMap)
                x, y = a['center_ij']
                i, j = [round(c/.04)+120-v for c, v in zip(row['center'], (x, y))]
                for name, layer in zip(grid_msg.layers, grid_msg.data, strict=True):
                    if name in a:
                        block = np.asarray(layer.data).reshape(241,241).T[i-8:i+9, j-8:j+9]
                        require(np.array_equal(a[name], block, equal_nan=True), 'crop mismatch ' + name)
                item['complete_grid_checked'] = True
            for name in ('h', 'hard', 'ob', 'me', 'residual', 's2'):
                value = float(a[name][8,8])
                item[name] = value if np.isfinite(value) else None
            details.append(item)
    refusal = next((r for r in status[1] if not r['ok']), None)
    return dict(ok=True, db3=str(path.resolve()), db3_sha256=sha256(path.read_bytes()).hexdigest(),
                matched_frames=n, compared_fields=keys, first_rejection=(
                    {k: refusal[k] for k in ('stamp_ns', 'version', 'status', 'why')} if refusal else None),
                cell_ij=[-1,97], diagnostic_frames=details,
                scope='Compared recorded sensor inputs and motion authorizations. The first run '
                'retained full cloud payload hashes and odometry poses, not serialized odometry bytes.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('first', type=Path)
    parser.add_argument('second', type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.first, args.second), ensure_ascii=False, indent=2, allow_nan=False))
