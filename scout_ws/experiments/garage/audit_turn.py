#!/usr/bin/env python3
"""Read-only audit of the single-goal Garage turn from A.

Exit 0 on passage, 1 for a valid record with unmet criteria, 2 for invalid data.
Use --steps to include every command, measured interval and support receipt.
"""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
import math
from pathlib import Path

import numpy as np

from audit_direction import ENDS, corners, edge_distance, gate, hull, load, support, swept_margin
from audit_navigation import require
from audit_pose import rotation


SPAWN = (40., 39., 3.17)
GOAL = (3.2, 2.4, 0.)
TOL = 1.e-9
ROLL, ROLL_DISTANCE, LEG_DISTANCE = 3., .40, .20
AXIS, TURN = 15., 89.


def check_attitude(p, row):
    """Compare both quaternion records with an independent Rz Ry Rx reconstruction."""
    expected = rotation(p)
    worst = 0.
    for key in ('entity_xyzw', 'odom_xyzw'):
        x, y, z, w = row[key]
        require(abs(math.hypot(x, y, z, w)-1.) < 1.e-7, 'invalid quaternion')
        actual = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                           [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                           [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
        worst = max(worst, float(np.max(np.abs(expected-actual))))
    require(worst < 5.e-7, 'RPY differs from quaternion')
    return worst


def segments(steps, rolled=False):
    """Maximal consecutive translations in one actual direction and gear."""
    groups = []
    current = None
    for step in steps:
        bearing = step['bearing_rad']
        if bearing is None or (rolled and not step['roll_sign']):
            current = None
            continue
        if (not current or current[0]['action'] != step['action'] or
                abs(math.remainder(bearing-current[0]['bearing_rad'], math.tau)) > 1.e-5 or
                (rolled and current[0]['roll_sign'] != step['roll_sign'])):
            current = []
            groups.append(current)
        current.append(step)
    result = []
    for group in groups:
        dx, dy, _ = map(math.fsum, zip(*(s['delta_xyz_m'] for s in group)))
        rolls = [r for s in group for r in s['roll_deg']]
        result.append(dict(from_v=group[0]['authorized_v'], to_v=group[-1]['observed_v'],
                           steps=len(group), action=group[0]['action'],
                           bearing_deg=math.degrees(math.atan2(dy, dx)),
                           distance_xy_m=math.fsum(s['distance_xy_m'] for s in group),
                           distance_3d_m=math.fsum(s['distance_3d_m'] for s in group),
                           roll_range_deg=[min(rolls), max(rolls)],
                           whole_sweep_outside_xy_m=math.fsum(s['distance_xy_m'] for s in group
                                                              if s['sweep_gap_lower_m'] > 0.)))
    return result


def summarize(steps):
    moving = [s for s in steps if s['action'] != 'hold']
    travel = [s for s in steps if s['bearing_rad'] is not None]
    return dict(intervals=len(steps), actions=dict(Counter(s['action'] for s in steps)),
                travel_xy_m=math.fsum(s['distance_xy_m'] for s in travel),
                travel_3d_m=math.fsum(s['distance_3d_m'] for s in travel),
                rolled_travel_xy_m=math.fsum(s['distance_xy_m'] for s in travel if s['roll_sign']),
                executed_support=dict(Counter(s['executed_after']['source'] for s in steps)),
                moving_plan_support=dict(Counter(s['plan_before']['source'] for s in moving)),
                moving_plan_gates=dict(Counter(s['gates_before']['source'] for s in moving)),
                translating_plan_gates=dict(Counter(s['gates_before']['source'] for s in travel)),
                directly_supported_travel_xy_m=math.fsum(s['distance_xy_m'] for s in travel
                    if s['executed_after']['source'] == 'direct_only'))


def audit(root, verbose=False):
    result, poses, stamps, rows, statuses, hashes = load(root)
    meta_raw = (root/'run.json').read_bytes()
    hashes['run.json'] = sha256(meta_raw).hexdigest()
    meta = json.loads(meta_raw)
    args = meta['arguments']
    require(meta['mode'] == 'navigation' and meta['domain_id'] == 79 and
            meta['localhost_only'] is True, 'not a local domain 79 navigation trial')
    requested = list(map(float, args['goal'].split(',')))
    require(len(requested) == 3 and math.dist(requested, result['target']) < 1.e-7,
            'goal argument and receipts differ')
    nav = (root/'navigation.jsonl').read_bytes()
    require(sha256(nav).hexdigest() == hashes['navigation.jsonl'], 'changed navigation record')
    ht = {e['stamp_ns']: e['ht_sha256'] for e in map(json.loads, nav.splitlines()) if e['topic'] == 'ht'}
    require(sorted(ht) == stamps and all(len(bytes.fromhex(ht[t])) == 32 for t in stamps),
            'missing HT digest')
    worst = max(check_attitude(p, r) for p, r in zip(poses, rows, strict=True))
    origin = poses[0, :2]
    gaps = [float(edge_distance(hull(corners(p)), origin)-3.) for p in poses]
    # Recenter on this run's fixed measured origin for the first disk in swept_margin.
    local = poses.copy()
    local[:, :2] += ENDS[0, :2]-origin
    steps = []
    for i, (p, q) in enumerate(zip(poses, poses[1:]), 1):
        before, after, r = statuses[i-1], statuses[i], rows[i]
        delta = q-p
        dyaw = math.remainder(delta[5], math.tau)
        xy, length = math.hypot(*delta[:2]), math.hypot(*delta[:3])
        d, a = r['signed_m'], r['turn_rad']
        bearing, roll_sign = None, 0
        rolls = [math.degrees(t[3]) for t in (p, q)]
        if xy > 2.e-7:
            projection = float(delta[:3] @ rotation(p)[:, 0])
            require(d*projection > 0 and not a and abs(dyaw) < 1.e-7, 'wrong travel direction')
            action = 'forward' if projection > 0 else 'reverse'
            bearing = math.atan2(delta[1], delta[0])
            if min(map(abs, rolls)) >= ROLL and rolls[0]*rolls[1] > 0:
                roll_sign = 1 if rolls[0] > 0 else -1
        elif abs(dyaw) > 1.e-7:
            require(not d and a*dyaw > 0 and length <= 2.e-6, 'wrong pivot direction')
            action = 'pivot'
        else:
            require(length <= 2.e-6, 'unexpected vertical motion')
            action = 'hold'
        end = local[i].copy()
        end[5] = local[i-1, 5]+dyaw
        gap = float(swept_margin(local[i-1], end)[0])
        steps.append(dict(authorized_v=i, observed_v=i+1, stamp_ns=stamps[i-1:i+1],
                          status=before['status'], plan_ok=before['ok'], source_version=r['source_version'],
                          plan_ns=r['source_plan_ns'], nav_ack_ns=r['nav_ack_ns'],
                          command_signed_m=d, command_turn_rad=a, action=action,
                          measured_end_xyz_rpy=q.tolist(), delta_xyz_m=delta[:3].tolist(),
                          distance_xy_m=xy, distance_3d_m=length, bearing_rad=bearing,
                          delta_yaw_deg=math.degrees(dyaw), roll_deg=rolls, roll_sign=roll_sign,
                          prior_gap_m=gaps[i-1:i+1], sweep_gap_lower_m=gap,
                          plan_before=support(before, 'swept'), gates_before=gate(before),
                          executed_after=support(after, 'executed'), ht_before_sha256=ht[stamps[i-1]],
                          feedback_cloud_sha256=r['cloud_sha256']))
    legs, rolled = segments(steps), segments(steps, True)
    sustained = [leg for leg in legs if leg['distance_xy_m']+TOL >= LEG_DISTANCE]
    pairs = [(abs(math.remainder(a['bearing_deg']-b['bearing_deg'], 180.)), a, b)
             for a, b in combinations(sustained, 2)]
    best = max(pairs, key=lambda item: item[0], default=None)
    longest = max((s['distance_xy_m'] for s in rolled), default=0.)
    net = math.fsum(s['delta_yaw_deg'] for s in steps)
    gross = math.fsum(abs(s['delta_yaw_deg']) for s in steps)
    outside = [s for s in steps if s['sweep_gap_lower_m'] > 0.]
    last_overlap = max((i for i, s in enumerate(steps) if s['sweep_gap_lower_m'] <= 0.), default=-1)
    tail = steps[last_overlap+1:]
    criteria = dict(
        spawn_A=bool(args['spawn'] == 'slope' and
            math.dist(tuple(map(float, args['spawn_xyz'].split(','))), SPAWN) < 1.e-7 and
            abs(math.remainder(float(args['spawn_yaw'])-math.pi/2, math.tau)) < 1.e-7 and
            math.dist(poses[0, :2], SPAWN[:2]) < 1.e-6 and abs(poses[0, 2]-ENDS[0, 2]) < .0005 and
            abs(math.remainder(poses[0, 5]-math.pi/2, math.tau)) < 1.e-6),
        expected_single_goal=math.dist(requested, GOAL) < 1.e-7,
        recorded_goal_reached=result['arrived'], original_mission_passed=result['mission_passed'],
        geometry_and_sampled_beams_clear=bool(result['sweep_ok'] and result['beams_ok']),
        final_whole_prism_outside=gaps[-1] > 0.,
        continuous_same_sign_roll=longest+TOL >= ROLL_DISTANCE,
        two_sustained_travel_axes=bool(best and best[0]+TOL >= AXIS),
        measured_net_turn=abs(net)+TOL >= TURN)
    return dict(run=root.name, passed=all(criteria.values()), criteria=criteria,
                met=[k for k, value in criteria.items() if value],
                unmet=[k for k, value in criteria.items() if not value],
                frames=len(rows), raw_sha256=hashes, auditor_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                expected_goal=GOAL, requested_goal=requested, remaining_m=result['remaining_m'],
                remaining_yaw_rad=result['remaining_yaw_rad'], first_rejection=result['first_rejection'],
                start_world_xyz_rpy=poses[0].tolist(), end_world_xyz_rpy=poses[-1].tolist(),
                max_rotation_matrix_error=worst, net_yaw_deg=net, absolute_yaw_travel_deg=gross,
                pitch_range_deg=np.degrees([poses[:, 4].min(), poses[:, 4].max()]).tolist(),
                roll_range_deg=np.degrees([poses[:, 3].min(), poses[:, 3].max()]).tolist(),
                longest_rolled_xy_m=longest, rolled_segments=rolled, travel_segments=legs,
                maximum_axis_separation_deg=best[0] if best else None,
                most_separated_sustained_pair=list(best[1:]) if best else None,
                first_whole_prism_outside_v=next((v for v, x in enumerate(gaps, 1) if x > 0.), None),
                final_whole_prism_gap_m=gaps[-1],
                first_full_outside_interval_end_v=outside[0]['observed_v'] if outside else None,
                final_outside_tail_start_v=tail[0]['authorized_v'] if tail else None,
                all_steps=summarize(steps), whole_sweeps_outside=summarize(outside),
                uninterrupted_outside_tail=summarize(tail),
                thresholds=dict(min_endpoint_abs_roll_deg=ROLL, min_same_sign_continuous_xy_m=ROLL_DISTANCE,
                                min_each_leg_xy_m=LEG_DISTANCE, min_axis_separation_deg=AXIS,
                                min_abs_net_yaw_deg=TURN, rounding_tolerance=TOL),
                support_order=['total', 'direct', 'prior_only', 'unsupported', 'hard', 'expired_prior'],
                scope='Entity displacements and wrapped yaw increments between 100 ms samples. '
                      'Contiguous XY translations stop at holds, pivots, reversals or a bearing shift over '
                      '1e-5 rad. Roll requires both sampled endpoints, not a stationary tilt. '
                      'Travel axes are modulo 180 degrees. Distances outside the start disk count only '
                      'complete intervals whose interpolated tilted 0.97 x 0.74 x 1 m prism clears 3 m. '
                      'No sub-tick contact claim. Support after movement covers the reported executed sweep. '
                      'Support and gates before movement describe entire plans, not individual causal scores. '
                      'Outside distance and plan gate composition are diagnostics only.',
                **({'steps': steps} if verbose else {}))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run', type=Path)
    cli.add_argument('--steps', action='store_true')
    args = cli.parse_args()
    try:
        data = audit(args.run, args.steps)
        print(json.dumps(data, allow_nan=False, separators=(',', ':')))
        return 0 if data['passed'] else 1
    except (OSError, ValueError, KeyError, IndexError, TypeError, OverflowError) as exc:
        print(json.dumps(dict(passed=False, invalid_record=str(exc))))
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
