#!/usr/bin/env python3
"""Post-run check of command provenance, reported coverage and actual motion.

An internally consistent failure is a valid audit result. See mission_passed for
the separate 3.6 m Garage navigation criterion. Only consumes closed run records.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import statistics

import numpy as np

from audit_pose import TICK, read_poses, rotation


def require(test, message):
    if not test:
        raise ValueError(message)


def lower_bound(pose, xy):
    """Conservative XY distance of the full tilted 0.97 x 0.74 x 1 m volume.

    Project the prism onto the outward radial axis. This accounts for both
    roll/pitch and the upper body overhang under either sign of the slope.
    """
    radius = math.hypot(*xy)
    if radius < 1.e-9:
        return 0.
    projection = np.asarray(xy) @ rotation(pose)[:2, :] / radius
    return max(0., radius - .485*abs(projection[0]) - .37*abs(projection[1]) + min(0., projection[2]))


def audit(root):
    raw = (root / 'trajectory.jsonl').read_bytes()
    poses, stamps = read_poses(raw)
    traj = [json.loads(line) for line in raw.splitlines()]
    require(stamps[0] == TICK, 'missing first scan')
    geometry = {}
    for name in ('sweep', 'beams'):
        check = json.loads((root / (name+'.json')).read_text())
        require(check['trajectory_sha256'] == sha256(raw).hexdigest(), 'mismatched ' + name)
        geometry[name] = check
    nav = (root / 'navigation.jsonl').read_bytes()
    needed = ('points', 'odom', 'elevation', 'ht', 'path', 'navigation_status')
    messages = {k: {} for k in needed}
    executed = set()
    for line in nav.splitlines():
        event = json.loads(line)
        kind = event['topic']
        row = event.get('result', event)
        if kind == 'execution_status' and row['sync_nav'] and row['scene'] == 'garage':
            executed.add(row['stamp_ns'])
        if kind not in messages:
            continue
        t = row['stamp_ns']
        require(t not in messages[kind], f'duplicate {kind} at {t}')
        messages[kind][t] = row
    for name, series in messages.items():
        require(sorted(series) == stamps, 'missing or extra '+name)
    require(executed.issuperset(stamps), 'missing execution feedback')
    finish = json.loads((root / 'finish.log').read_text().split('GARAGE_DONE ')[-1])
    require(finish['stamp_ns'] == finish['nav_ack_ns'] == stamps[-1], 'incomplete final acknowledgment')
    expected_prior = sum((abs(i)*4+2)**2 + (abs(j)*4+2)**2 <= 300**2
                         for i in range(-75,76) for j in range(-75,76))
    counts, shifts = Counter(), []
    navs, grades = [], []
    first_no, first_prefix, outside, outside_centre = None, None, None, None
    position_error = angle_error = 0.
    bad_cells, measured_sizes = [], []
    for i, (ts, row, pose) in enumerate(zip(stamps, traj, poses, strict=True)):
        points, odom, elevation, ht, path, status = [messages[k][ts] for k in needed]
        require(all(m['frame'] == 'map' for m in (points, odom, elevation, ht, path)), 'unexpected frame')
        require(points['points'] == row['points'] and elevation['points'] > 0, 'point count mismatch')
        require(odom['xyz'] == row['odom_xyz'] and odom['xyzw'] == row['odom_xyzw'], 'odom wire mismatch')
        require(row['position_error_m'] <= 2e-7 and row['quaternion_error'] <= 1e-7, 'entity mismatch')
        require(status['version'] == i+1 and status['plan_ns'] == status['map_ns'] == ts,
                f'plan clock mismatch at {ts}')
        require(status['prior_cells'] == expected_prior, 'unexpected prior size')
        require(status['measured_cells'] == ht['measured_union'] and
                abs(status['measured_m2'] - ht['measured_union']*.04**2) < 1e-6,
                f'measured area differs from independent union of /scout/ht me at {ts}')
        require(path['poses'] == status['path_poses'] and (status['ok'] or not path['poses']),
                'unrevoked or missing path')
        if status['ok']:
            require(status['swept_unsupported_cells'] == status['swept_hard_cells'] == 0,
                    'unsupported nominal route')
        if status.get('executed_unsupported_cells') != 0 or status.get('executed_hard_cells') != 0:
            bad_cells.append(ts)
        if not status['ok'] and first_no is None:
            first_no = {k: status.get(k) for k in ('stamp_ns','version','status','why','measured_pose')}
        if status.get('intermediate') and first_prefix is None:
            first_prefix = {k:status.get(k) for k in ('version','path_m','terminal_reason','prior_gates','scored_gates')}
        xy = np.array([row['map_x'],row['map_y']])
        require(np.linalg.norm(xy-odom['xyz'][:2]) <= 2e-7, 'entity translation mismatch')
        radius = lower_bound(pose, xy)
        if outside is None and radius > 3.:
            outside = ts
        if outside_centre is None and math.hypot(*xy) > 3.:
            outside_centre = ts
        d, a = row['signed_m'], row['turn_rad']
        prev_ts = stamps[i-1] if i else -1
        if i == 0:
            require(not d and not a and math.hypot(*xy) < 1e-8, 'initial frame must be stationary at origin')
        else:
            prev = navs[-1]
            require(row['nav_ack_ns'] == prev_ts and row['source_version'] == prev['version'],
                    'missing feedback dependency')
            if d or a:
                require(prev['ok'] is True and row['source_plan_ns'] == prev_ts and prev['path_poses'] > 0
                        and row['state'] == 'tracking', 'motion without current authorization')
                require(not (d and a) and abs(d) <= .10000001 and abs(a) <= math.pi/20+1e-8,
                        'motion outside controller envelope')
                counts['moves'] += 1
                if prev['prior_gates']:
                    counts['moves_with_prior_gates_on_plan'] += 1
                if prev['scored_gates']:
                    counts['moves_with_scored_gates_on_plan'] += 1
                require(row['cloud_sha256'] != traj[i-1]['cloud_sha256'], 'unchanged scan after movement')
            if not prev['ok']:
                counts['stopped_after_rejection'] += 1
                require(not d and not a, 'moved after rejection')
            # Applicable to the single-plane experiment, not a ramp transition.
            predicted = poses[i-1,:3] + rotation(poses[i-1])[:,0]*d
            position_error = max(position_error, float(np.linalg.norm(pose[:3]-predicted)))
            angle_error = max(angle_error, abs(math.remainder(pose[5]-poses[i-1,5]-a, math.tau)))
        grades.append(ht.get('slope_deg_median'))
        shifts.append(ht.get('slope_median'))
        measured_sizes.append(status['measured_m2'])
        navs.append(status)
    require(position_error < 2e-6 and angle_error < 1e-7, 'command and measured pose differ on grade')
    require(all(a <= b for a,b in zip(measured_sizes,measured_sizes[1:])), 'lost cumulative coverage')
    last = navs[-1]
    target = last['requested_goal']
    require(all(r['requested_goal'] == target for r in navs), 'goal changed')
    remaining = math.dist(target[:2], xy)
    heading = abs(math.remainder(target[2]-poses[-1,5], math.tau))
    arrived = bool(last['at_final_goal'] and finish['at_final_goal'] and remaining < 1e-5 and heading < 1e-5)
    safe = not bad_cells and all(g['ok'] for g in geometry.values())
    full = radius > 3. and last['executed_prior_cells'] == 0
    return dict(audit_complete=True, mission_passed=bool(arrived and safe and full), arrived=arrived,
                target=target, final_map_xyz=traj[-1]['odom_xyz'], remaining_m=remaining, remaining_yaw_rad=heading,
                frames=len(stamps), matched_sensor_map_path_status_frames=len(navs),
                simulation_ns=stamps[-1], feedback_intervals=len(traj)-1,
                states=dict(Counter(r['status'] for r in navs)), actions=dict(counts),
                first_prefix=first_prefix, first_rejection=first_no, finished=finish['reason'],
                distance_3d_m=geometry['sweep']['distance_m'], delta_z_m=geometry['sweep']['delta_z_m'],
                max_step_position_error_m=position_error, max_step_yaw_error_rad=angle_error,
                slope=dict(pitch_deg=math.degrees(float(poses[0,4])),
                           ht_median_deg=statistics.median(g for g in grades if g is not None),
                           ht_gradient_xy_median=np.median([s for s in shifts if s is not None], axis=0).tolist()),
                initial_measured_m2=measured_sizes[0], final_measured_m2=measured_sizes[-1],
                independent_measured_union_matches=True, fixed_prior_cells=expected_prior,
                centre_first_outside_ns=outside_centre, whole_prism_first_outside_ns=outside,
                final_prism_min_xy_lower_bound_m=radius, whole_prism_outside_at_finish=bool(radius > 3.),
                final_support={k:last[k] for k in last if k.startswith('executed_')},
                executed_conflict_or_unsupported_ns=bad_cells, sweep_ok=geometry['sweep']['ok'],
                beam_samples_checked=geometry['beams']['checked_hits'], beams_ok=geometry['beams']['ok'],
                trajectory_sha256=sha256(raw).hexdigest(), navigation_sha256=sha256(nav).hexdigest(),
                scope='Single planar grade. Independent ROS cumulative direct-cell union excludes the prior. '
                '3D envelope includes a 2 cm XY margin. Gate counts describe complete authorized plans, '
                'not exclusive causal effects on the next command.')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run', type=Path)
    result = audit(cli.parse_args().run)
    print(json.dumps(result, indent=2, allow_nan=False))
