#!/usr/bin/env python3
"""Offline directional audit of one closed Garage run or an opposed pair.

python3 -B audit_direction.py RUN [OPPOSITE_RUN] [--steps]
Read-only. Exit 0 for a completed 10 m traversal with a fully supported shared
middle, 1 for insufficient evidence or incomplete traversal, 2 for invalid data.
The verdict does not assert that any specific directional score caused a command.
"""
import argparse
from collections import Counter
from hashlib import sha256
from itertools import product
import json
import math
from pathlib import Path

import numpy as np

from audit_navigation import audit as audit_navigation, require
from audit_pose import GARAGE_HASH, read_poses, rotation
from audit_beams import TABLE_HASH

# Qualification fixture coordinates, never a pose source. The reciprocal trial
# has a separate origin. Both disks are checked on *each* observed trajectory.
ENDS = np.array([[40., 39., 3.169197572714666], [40., 49., 2.3835852653277194]])
LOW, HIGH = 42.72, 45.28
CORNERS = np.array(list(product((-.485, .485), (-.37, .37), (0., 1.))))
RADIUS = float(np.linalg.norm(CORNERS, axis=1).max())
EPS = 1.e-9


def digest(raw):
    return sha256(raw).hexdigest()


def load(root):
    names = ('trajectory.jsonl', 'navigation.jsonl', 'result.json', 'sweep.json',
             'beams.json', 'finish.log')
    blobs = {name: (root/name).read_bytes() for name in names}
    hashes = {key: digest(data) for key, data in blobs.items()}
    result, sweep, beams = (json.loads(blobs[k+'.json']) for k in ('result', 'sweep', 'beams'))
    for summary in (result, sweep, beams):
        require(summary['trajectory_sha256'] == hashes['trajectory.jsonl'], 'trajectory hash mismatch')
    require(result['navigation_sha256'] == hashes['navigation.jsonl'], 'navigation hash mismatch')
    require(sweep['mesh_sha256'] == beams['mesh_sha256'] == GARAGE_HASH
            and beams['table_sha256'] == TABLE_HASH, 'unexpected native mesh or calibration')
    # Recompute the closed-loop cross-topic and command-provenance result,
    # independently of the retained result file. Checks finish.log as well.
    require(audit_navigation(root) == result, 'result differs from recorded feedback')
    poses, stamps = read_poses(blobs['trajectory.jsonl'])
    rows = [json.loads(line) for line in blobs['trajectory.jsonl'].splitlines()]
    require(sweep['poses'] == beams['frames'] == result['frames'] == len(stamps)
            and sweep['checked_stamp_range_ns'] == [stamps[0], stamps[-1]]
            and beams['checked_hits'] == sum(len(r['beams']) for r in rows)
            and all(len(r['beams']) == 9 for r in rows), 'inconsistent audit extent')
    require(sweep['ok'] == (sweep['envelope']['flagged_intervals'] == 0
            and sweep['ground']['missing'] == sweep['ground']['height_flags'] == 0)
            and beams['ok'] == (beams['flagged_hits'] == 0), 'contradictory audit verdict')
    shift = np.array([[r['x']-r['map_x'], r['y']-r['map_y']] for r in rows])
    require(np.max(np.abs(shift-poses[0, :2])) < 2.e-7, 'map translation changed')
    events = [json.loads(line) for line in blobs['navigation.jsonl'].splitlines()]
    by_time = {r['result']['stamp_ns']: r['result'] for r in events
               if r['topic'] == 'navigation_status'}
    status = [by_time[t] for t in stamps]
    for p, r, s in zip(poses, rows, status, strict=True):
        require(abs(p[2]-r['odom_xyz'][2]) <= 2.e-7
                and math.dist(s['measured_pose'][:2], r['odom_xyz'][:2]) <= 2.e-7
                and abs(math.remainder(s['measured_pose'][2]-p[5], math.tau)) < 2.e-7,
                'navigation and world poses disagree')
    for name in names:
        require(digest((root/name).read_bytes()) == hashes[name], 'run changed while reading')
    return result, poses, stamps, rows, status, hashes


def cross(o, a, b):
    return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])


def hull(xy):
    """Counterclockwise 2D convex hull of projected 3D corners."""
    points = sorted(set(map(tuple, xy.tolist())))

    def chain(seq):
        result = []
        for p in seq:
            while len(result) >= 2 and cross(result[-2], result[-1], p) <= 0:
                result.pop()
            result.append(p)
        return result[:-1]

    boundary = chain(points) + chain(reversed(points))
    require(len(boundary) >= 3, 'degenerate footprint')
    return boundary


def edge_distance(poly, centre):
    """Exact Euclidean distance from the disk centre to a filled convex hull."""
    inside, distance = True, math.inf
    for p, q in zip(poly, poly[1:]+poly[:1]):
        inside &= cross(p, q, centre) >= 0.
        a, b = p[0]-centre[0], p[1]-centre[1]
        x, y = q[0]-p[0], q[1]-p[1]
        f = min(1., max(0., -(a*x+b*y)/(x*x+y*y)))
        distance = min(distance, math.hypot(a+f*x, b+f*y))
    return 0. if inside else distance


def corners(p):
    return (CORNERS @ rotation(p).T)[:, :2] + p[:2]


def clearance(projected, pad=0.):
    polygon = hull(projected)
    return [max(0., edge_distance(polygon, point)-pad)-3. for point in ENDS[:, :2]]


def swept_margin(a, b):
    # Under linear xyz and unwrapped RPY, a corner's second derivative in
    # normalized time is bounded by R*(sum of absolute Euler changes)^2.
    # The chord error is at most one eighth of that bound. Subdivide large
    # rotations to keep this allowance below 0.02 mm per subinterval.
    delta = b-a
    angle = float(np.abs(delta[3:]).sum())
    n = max(1, math.ceil(angle/.01))
    pad = RADIUS*(angle/n)**2/8. + 1.e-10
    previous = corners(a)
    best = [math.inf, math.inf]
    for k in range(1, n+1):
        following = corners(a+delta*(k/n))
        bound = clearance(np.vstack((previous, following)), pad)
        best = [min(v, w) for v, w in zip(best, bound)]
        previous = following
    return best


def support(s, prefix):
    names = ('support', 'measured', 'prior', 'unsupported', 'hard', 'expired_prior')
    values = [s.get(prefix+'_'+k+'_cells') for k in names]
    if not all(type(q) is int and q >= 0 for q in values):
        return dict(source='unconfirmed', cells=values)
    total, direct, prior, unknown, hard, expired = values
    require(total == prior + direct + unknown and expired <= prior and hard <= total,
            'support counts do not add up')
    source = ('unconfirmed' if not total else 'conflict_or_gap' if unknown or hard else
              'prior_included' if prior else 'direct_only')
    return dict(source=source, cells=values)


def gate(s):
    all_gates, prior, scored = (s.get(k) for k in ('directional_gates','prior_gates','scored_gates'))
    if not all(type(n) is int and n >= 0 for n in (all_gates, prior, scored)):
        return dict(source='unconfirmed', prior=prior, scored=scored)
    require(prior + scored == all_gates, 'gate counts do not add up')
    return dict(source=('mixed' if prior and scored else 'prior_only' if prior else
                        'scored_only' if scored else 'none'),
                prior=prior, scored=scored, minimum_plan_margin=s.get('gate_margin'))


def split(start, end, heading):
    delta = end-start
    delta[5] = math.remainder(delta[5], math.tau)
    cuts = [0., 1.]
    if abs(delta[1]) > EPS:
        cuts.extend(t for y in (LOW, HIGH) if EPS < (t := (y-start[1])/delta[1]) < 1-EPS)
    cuts.sort()
    for l, r in zip(cuts, cuts[1:]):
        a, b = start+l*delta, start+r*delta
        y = (a[1]+b[1])/2.
        region = 'south' if y < LOW-EPS else 'north' if y > HIGH+EPS else 'middle'
        reference = lambda p: ENDS[0, 2] + (p[1]-39.)*(ENDS[1, 2]-ENDS[0, 2])/10.
        yield dict(region=region, fraction=[l, r], y=[float(a[1]), float(b[1])],
                   interpolated_sweep_margin_lower_m=swept_margin(a, b),
                   max_abs_x_error_m=max(abs(a[0]-40.), abs(b[0]-40.)),
                   max_abs_chord_z_error_m=max(abs(p[2]-reference(p)) for p in (a, b)),
                   max_heading_error_rad=max(abs(math.remainder(p[5]-heading, math.tau)) for p in (a, b)),
                   distance_3d_m=float(np.linalg.norm(b[:3]-a[:3])))


def summarize(parts):
    if not parts:
        return dict(intervals=0, evidence='not_entered')
    segments = [part for _, part in parts]
    moves = [step for step, _ in parts if step['action'] != 'hold']
    minimum = [min(f['interpolated_sweep_margin_lower_m'][k] for f in segments) for k in (0, 1)]
    return dict(intervals=len(parts), moving_intervals=len(moves),
                first_stamp_pair_ns=parts[0][0]['stamp_ns'], last_stamp_pair_ns=parts[-1][0]['stamp_ns'],
                y_range_m=[min(min(p['y']) for p in segments), max(max(p['y']) for p in segments)],
                distance_3d_m=sum(v['distance_3d_m'] for v in segments),
                max_abs_x_error_m=max(v['max_abs_x_error_m'] for v in segments),
                max_abs_chord_z_error_m=max(v['max_abs_chord_z_error_m'] for v in segments),
                max_heading_error_rad=max(v['max_heading_error_rad'] for v in segments),
                swept_min_margin_lower_m=minimum, outside_both=bool(min(minimum) > 0.),
                measured_feedback_sources=dict(Counter(s['executed_after']['source'] for s, _ in parts)),
                authorizing_plan_support=dict(Counter(s['plan_before']['source'] for s in moves)),
                authorizing_plan_gates=dict(Counter(s['gates_before']['source'] for s in moves)),
                every_executed_sweep_reported_direct=all(
                    s['executed_after']['source'] == 'direct_only' for s, _ in parts),
                every_moving_plan_reported_direct=bool(moves) and all(
                    s['plan_before']['source'] == 'direct_only' for s in moves),
                every_moving_plan_reported_scored_only=bool(moves) and all(
                    s['gates_before']['source'] == 'scored_only' for s in moves))


def inspect(root, verbose=False):
    result, poses, stamps, rows, status, hashes = load(root)
    start = int(np.linalg.norm(poses[0, :2]-ENDS[1, :2]) < np.linalg.norm(poses[0, :2]-ENDS[0, :2]))
    sign = 1-2*start
    heading = sign*math.pi/2
    target = result['target']
    correct_start = (math.dist(poses[0, :2], ENDS[start, :2]) < 1.e-5
                     and abs(poses[0, 2]-ENDS[start, 2]) < .0005
                     and abs(math.remainder(poses[0, 5]-heading, math.tau)) < 1.e-5)
    correct_goal = (math.dist(target[:2], [0., 10.*sign]) < 1.e-5
                    and abs(math.remainder(target[2]-heading, math.tau)) < 1.e-5)
    correct_end = math.dist(poses[-1, :2], ENDS[1-start, :2]) < 1.e-5 and abs(
        poses[-1, 2]-ENDS[1-start, 2]) < .0005
    steps, groups, visits = [], {k: [] for k in ('south', 'middle', 'north')}, []
    current = None
    vertex = [clearance(corners(p)) for p in poses]
    for i, (p, q) in enumerate(zip(poses, poses[1:]), 1):
        before, after, row = status[i-1], status[i], rows[i]
        action = 'travel' if row['signed_m'] else 'pivot' if row['turn_rad'] else 'hold'
        fragments = list(split(p, q, heading))
        step = dict(stamp_ns=stamps[i-1:i+1], action=action, version_before=before['version'],
                    map_feedback_version=after['version'], plan_authorized=before['ok'],
                    before_margin_m=vertex[i-1], after_margin_m=vertex[i],
                    executed_after=support(after, 'executed'), plan_before=support(before, 'swept'),
                    gates_before=gate(before), pieces=fragments)
        steps.append(step)
        for piece in fragments:
            region = piece['region']
            groups[region].append((step, piece))
            if region == 'middle':
                if current is None:
                    current = []
                    visits.append(current)
                current.append((step, piece))
            else:
                current = None
    summaries = {k: summarize(v) for k, v in groups.items()}
    middle = summaries['middle']
    ranges = []
    for visit in visits:
        first, last = visit[0][1]['y'][0], visit[-1][1]['y'][1]
        ranges.append(dict(y_from_to_m=[first, last], complete_in_requested_direction=bool(
            abs(first-(LOW if sign > 0 else HIGH)) < EPS and
            abs(last-(HIGH if sign > 0 else LOW)) < EPS), **summarize(visit)))
    checks = dict(expected_spawn=bool(correct_start), expected_10m_target=correct_goal,
                  native_opposite_endpoint=bool(correct_end), original_mission_passed=result['mission_passed'],
                  complete_middle_pass=any(v['complete_in_requested_direction'] for v in ranges),
                  middle_centre_in_x40_grid_column=bool(middle['intervals'] and middle['max_abs_x_error_m'] < .02),
                  whole_middle_outside_both=middle.get('outside_both') is True,
                  middle_executed_direct_only=middle.get('every_executed_sweep_reported_direct') is True,
                  middle_authorized_plans_direct_only=middle.get('every_moving_plan_reported_direct') is True,
                  middle_authorized_plans_scored_only=middle.get('every_moving_plan_reported_scored_only') is True)
    out = dict(run=str(root), raw_sha256=hashes, frames=len(rows), actual_target=target,
               candidate_direction='uphill' if start else 'downhill',
               original_mission_passed=result['mission_passed'], original_first_rejection=result['first_rejection'],
               first_world_xyz=poses[0, :3].tolist(), last_world_xyz=poses[-1, :3].tolist(),
               complete_10m_and_middle_evidence=all(checks.values()), criteria=checks,
               unconfirmed=[k for k, passed in checks.items() if not passed],
               region_summaries=summaries, middle_visits=ranges,
               actual_middle_same_4cm_x_column=checks['middle_centre_in_x40_grid_column'],
               actual_middle_centreline_within_10um=bool(middle['intervals'] and middle['max_abs_x_error_m'] <= 1.e-5),
               common_cell_directional_score_comparison='unconfirmed')
    if verbose:
        out['steps'] = steps
    return out


def report(roots, verbose=False):
    runs = [inspect(root, verbose) for root in roots]
    ok = all(r['complete_10m_and_middle_evidence'] for r in runs)
    pair = None
    if len(runs) == 2:
        a, b = runs
        opposite = a['candidate_direction'] != b['candidate_direction']
        independent = all(a['raw_sha256'][k] != b['raw_sha256'][k] for k in
                          ('trajectory.jsonl', 'navigation.jsonl'))
        overlap = all(r['actual_middle_same_4cm_x_column'] for r in runs)
        ok = ok and opposite and independent and overlap
        pair = dict(opposite=opposite, different_raw_records=independent,
                    both_centres_in_x40_column=overlap, both_traversals_with_middle_evidence=ok,
                    matched_directional_decisions='unconfirmed')
    return dict(ok=ok, runs=runs, pair=pair,
                conventions=dict(prior_centres_xy=ENDS[:, :2].tolist(), radius_m=3.,
                    middle_world_y_m=[LOW, HIGH], reference_world_x_m=40.,
                    comparison_column='Conservative abs(x - 40 m) < 2 cm for the centre of the 4 cm grid column. '
                    'Leaving the column does not itself mean a navigation failure.',
                    envelope_m=[.97, .74, 1.], margin_order=['south_origin', 'north_origin'],
                    signed_margin='Minimum distance from projected full prism to origin minus 3 m. '
                    'Positive means wholly outside. Two disks are comparison geometry, not simultaneous priors.',
                    interpolation='Measured ticks are 100 ms apart. Piece boundaries use linear xyz and '
                    'unwrapped RPY. Swept margins include a conservative corner chord allowance. '
                    'No assertion about unseen sub-tick motion.',
                    support_cells_order=['total', 'direct', 'prior_only', 'unsupported', 'hard', 'expired_prior'],
                    provenance='Executed counts describe the arrived sweep on the new map. Plan support and '
                    'directional gates describe the preceding whole plan. Boundary pieces inherit their '
                    'parent tick counts. Counts cannot identify a particular gate, fresh return, common '
                    'scored cell, score value or causal directional advantage.',
                    integrity='Hashes identify retained bytes. Result is re-derived from logs. Sweep and '
                    'beam reports are cross-bound to the trajectory, not regenerated here.'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('opposite', type=Path, nargs='?')
    parser.add_argument('--steps', action='store_true', help='include every before/after margin and clipped piece')
    args = parser.parse_args()
    try:
        result = report([p for p in (args.run, args.opposite) if p is not None], args.steps)
        print(json.dumps(result, indent=2, allow_nan=False))
        raise SystemExit(0 if result['ok'] else 1)
    except (ValueError, OSError, KeyError, TypeError, OverflowError, IndexError) as error:
        print(json.dumps(dict(ok=False, invalid_input=str(error)), allow_nan=False))
        raise SystemExit(2)
