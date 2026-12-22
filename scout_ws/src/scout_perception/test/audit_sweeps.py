"""Offline check of feedback motions against the HT map available BEFORE each motion.

Uses the navigation footprint, no GPU recomputation, planning, ROS node or scene truth.
The arrival map is reported separately. It never authorizes an earlier movement.
"""
import argparse
from contextlib import closing
from hashlib import sha256
import json
from math import dist, hypot
from pathlib import Path
import sqlite3

import numpy as np
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from rclpy.serialization import deserialize_message

from scout_navigation.messages import stamp_ns, xytheta, decode_grid
from scout_navigation.motion import advance, angle, geometry, centre
from scout_navigation.prior import zone
from scout_navigation import lattice as T

TICK = 100_000_000
PRIOR = zone((0., 0.), (-76, -76), (153, 153))


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def messages(conn, topic, kind):
    sql = """SELECT messages.data FROM messages JOIN topics ON topics.id=messages.topic_id
             WHERE topics.name=? ORDER BY messages.timestamp,messages.id"""
    for (data,) in conn.execute(sql, ('/scout/' + topic,)):
        yield deserialize_message(data, kind)


def pose(row):
    return row['x'], row['y'], row['yaw']


def confirm_pose(expected, actual):
    require(dist(expected[:2], actual[:2]) < 1e-7 and abs(angle(expected[2]-actual[2])) < 1e-7,
            (expected, actual))


def motion(a, b):
    cmd = b['signed_m'], b['turn_rad']
    require(not (cmd[0] and cmd[1]), 'simultaneous translation and turn')
    origin = (*pose(a), 0)
    confirm_pose(advance(origin, cmd), pose(b))
    return geometry((0., 0.), origin, cmd)


def inspect(p, body, gates):
    ox, oy = (120+round(a/T.S) for a in p['xy'][:2])
    i, j = np.array([(ox-x, oy-y) for x, y in body]).T
    require(min(i.min(), j.min()) >= 0 and max(i.max(), j.max()) < 241, 'sweep outside frame')
    inside = np.array([q in PRIOR for q in body])
    me, veto, hard = (p[k][i, j] for k in ('me', 'ob', 'hard'))
    prior = inside & ~me & ~veto
    report = dict(body=len(body), outside_prior=int((~inside).sum()), measured=int(me.sum()),
                  measured_outside=int((me & ~inside).sum()), prior=int(prior.sum()),
                  unsupported=int((~me & ~prior).sum()), hard=int(hard.sum()), veto=int(veto.sum()),
                  expired_prior=int((p['expired'][i, j] & prior).sum()), gates=len(gates),
                  scored_gates=0, prior_gates=0, missing_gates=0, below_threshold=0)
    for x, y, k, z in gates:
        a, b = ox-x, oy-y
        require(0 <= a < 241 and 0 <= b < 241, 'HT gate outside frame')
        score = float(p['s'][k, a, b])
        if np.isfinite(score):
            report['scored_gates'] += 1
            report['below_threshold'] += int(score < z/100)
        elif (x, y) in PRIOR and centre((x, y, k, z)) in PRIOR:
            report['prior_gates'] += 1
        else:
            report['missing_gates'] += 1
    return report


def audit(folder, probe=None):
    db, trace = folder/'observations/observations_0.db3', folder/'trajectory.jsonl'
    rows = [json.loads(line) for line in trace.read_text().splitlines()]
    require(len(rows) >= 2 and pose(rows[0])[:2] == (0., 0.), 'expected fixed start')
    for n, r in enumerate(rows, 1):
        require(r['stamp_ns'] == n*TICK, ('missing readback', n))
    output = dict(run=folder.name, trajectory_sha256=sha256(trace.read_bytes()).hexdigest(),
                  readbacks=len(rows), envelope_m=[2*T.A, 2*T.B], ticks=[])
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1', uri=True)) as conn:
        for key, kind in (('points', PointCloud2), ('odom', Odometry)):
            count = 0
            for index, msg in enumerate(messages(conn, key, kind)):
                r = rows[index]
                require(msg.header.frame_id == 'map' and stamp_ns(msg.header) == r['stamp_ns'],
                        (key, index, 'stamp or frame'))
                if key == 'points':
                    require(sha256(msg.data).hexdigest() == r['cloud_sha256'], ('cloud hash', index))
                else:
                    confirm_pose(xytheta(msg.pose.pose), pose(r))
                count += 1
            if key == 'points':
                output['cloud_hashes_checked'] = count
                if not count:
                    # HT-only archives still allow an action audit, never a sensor rerun.
                    continue
            require(count == len(rows), (key, count, len(rows)))
        statuses = [json.loads(m.data) for m in messages(conn, 'navigation_status', String)]
        for index, grid in enumerate(messages(conn, 'ht', GridMap)):
            r, status = rows[index], statuses[index]
            p = decode_grid(grid)
            require(grid.header.frame_id == 'map' and p['ns'] == r['stamp_ns'] == status['stamp_ns']
                    and abs(p['xy'][2]-T.S) < 1.e-7, ('map misalignment', index))
            approved = p['me'] & p['v'] & ~p['ob']
            require(np.array_equal(p['ph'], p['me']) and not np.any(p['hard'] & ~p['ob'])
                    and not np.any(p['expired'] & (p['me'] | p['ob']))
                    and np.all(np.isfinite(p['s']) == approved[None]),
                    ('inconsistent HT masks', index))
            record = dict(frame=index+1, ns=p['ns'], pose=pose(r),
                          center_beyond_3m=hypot(*pose(r)[:2]) > 3+1.e-9)
            if probe is not None:
                u, v = [120+round(a/T.S)-b for a, b in zip(p['xy'], probe)]
                if 25 <= u < 216 and 25 <= v < 216:
                    box = np.s_[u-25:u+26, v-25:v+26]
                    score = float(p['s'][0, u, v])
                    record['probe'] = dict(xy=probe, measured=bool(p['me'][u, v]),
                                           scored_plus_x=score if np.isfinite(score) else None,
                                           context_measured=int(p['me'][box].sum()),
                                           context_expired=int(p['expired'][box].sum()))
            previous = rows[max(index-1, 0)]
            arrived = inspect(p, *motion(previous, r))
            record['after'] = arrived
            for field in ('measured', 'prior', 'unsupported', 'hard', 'expired_prior'):
                key = 'executed_'+field+'_cells'
                if key in status:
                    require(status[key] == arrived[field], (index, key, status[key], arrived[field]))
            if index+1 < len(rows):
                nxt = rows[index+1]
                require(nxt['source_plan_ns'] == nxt['nav_ack_ns'] == p['ns']
                        and nxt['source_version'] == status['version'], ('action provenance', index))
                record['moving'] = bool(nxt['signed_m'] or nxt['turn_rad'])
                record['before'] = inspect(p, *motion(r, nxt))
            output['ticks'].append(record)
    ticks = output['ticks']
    require(len(ticks) == len(statuses) and len(rows)-len(ticks) in (0, 1), 'incomplete HT or ACK')
    moving = [t for t in ticks if t.get('moving')]
    def first(condition):
        return next((t['frame'] for t in ticks if condition(t)), None)
    output.update(paired_frames=len(ticks), unpaired_tail=len(rows)-len(ticks),
                  motions=len(moving), center_first_beyond_3m=first(lambda t: t['center_beyond_3m']),
                  first_motion_touching_outside=first(lambda t: t.get('moving') and t['before']['outside_prior']),
                  fully_outside_motions=sum(t['before']['outside_prior']==t['before']['body'] for t in moving),
                  no_prior_motions=sum(not t['before']['prior'] and not t['before']['prior_gates']
                                       and not t['before']['unsupported'] and not t['before']['missing_gates']
                                       for t in moving),
                  motion_sums={k:sum(t['before'][k] for t in moving) for k in ticks[0]['before']},
                  arrival_sums={k:sum(t['after'][k] for t in ticks[1:]) for k in ticks[0]['after']})
    return output


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--probe', nargs=2, type=int, metavar=('I', 'J'))
    args = parser.parse_args()
    print(json.dumps(audit(args.run, args.probe), indent=2, allow_nan=False))
