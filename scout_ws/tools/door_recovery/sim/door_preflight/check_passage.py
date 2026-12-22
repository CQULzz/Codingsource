#!/usr/bin/env python3
"""Offline only. python3 -B check_passage.py RUN_DIR > report.json

RUN_DIR contains trajectory.jsonl, audit.jsonl and sweep.json. A completed
assessment exits 0 even when the robot failed. Missing or malformed inputs
exit 2. Only JSON is printed. No ROS, planner, simulator or GPU is loaded.
"""
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import sys


EPS = 1.e-9
STEP = 100_000_000
POS, ANG = .05, .08     # same tolerances as the independent path verifier
FIELDS = ('support', 'measured', 'prior', 'expired_prior', 'hard', 'unsupported')


def wrap(a):
    return math.remainder(a, math.tau)


def errors(p, q):
    return math.hypot(p[0]-q[0], p[1]-q[1]), abs(wrap(p[2]-q[2]))


def half_extents(yaw, a, b):
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    return a*c+b*s, a*s+b*c


def entry_distance(p, a, b, gate):
    """Exact distance between the finite entrance segment and a yawed box."""
    x, y, yaw = p
    left, right, entry, _ = gate
    c, s = math.cos(yaw), math.sin(yaw)
    # Transform segment endpoints to the body frame. Slab test catches a
    # segment cutting the body without containing any rectangle corner.
    endpoints = [(c*(u-x)+s*(entry-y), -s*(u-x)+c*(entry-y)) for u in (left, right)]
    lo, hi = 0., 1.
    for k, h in enumerate((a, b)):
        u = endpoints[0][k]
        d = endpoints[1][k]-u
        if abs(d) < 1.e-14:
            if abs(u) > h+EPS:
                lo = 2.
        else:
            s0, s1 = sorted(((-h-u)/d, (h-u)/d))
            lo, hi = max(lo, s0), min(hi, s1)
    if lo <= hi:
        return 0.
    distances = [math.hypot(max(abs(u)-a, 0.), max(abs(v)-b, 0.)) for u, v in endpoints]
    for u in (-a, a):
        for v in (-b, b):
            xp, yp = x+c*u-s*v, y+s*u+c*v
            distances.append(math.hypot(max(0., left-xp, xp-right), yp-entry))
    return min(distances)


def interval_margin(p, q, a, b, gate):
    """Lower bound on side clearances while the body overlaps the gate in y."""
    left, right, entry, exit_y = gate
    x, y, yaw = p
    dx, dy, turn = q[0]-x, q[1]-y, wrap(q[2]-yaw)
    # Translation: clip the parameter interval to actual longitudinal overlap.
    # Pivot: bound corner motion relative to each midpoint by its chord.
    pieces = max(1, math.ceil(abs(turn)/.002))
    padding = 2*math.hypot(a, b)*math.sin(abs(turn)/(4*pieces))
    margins = []
    for j in range(pieces):
        u, v = j/pieces, (j+1)/pieces
        hx, hy = half_extents(yaw + turn*(u+v)/2, a, b)
        hx += padding
        hy += padding
        if abs(dy) > EPS:
            t0, t1 = sorted(((entry-hy-y)/dy, (exit_y+hy-y)/dy))
            u, v = max(u, t0), min(v, t1)
            if u > v+EPS:
                continue
        elif y+hy < entry-EPS or y-hy > exit_y+EPS:
            continue
        xmin, xmax = sorted((x+u*dx, x+v*dx))
        margins.append(min(xmin-hx-left, right-xmax-hx))
    return min(margins, default=None)


def evidence(stamps, counts):
    selected = [counts[t] for t in stamps if t in counts]
    missing = [t for t in stamps if t not in counts]
    full = sum(v['measured'] == v['support'] and not any(v[k] for k in FIELDS[2:])
               for v in selected)
    return dict(frames=len(stamps), matched=len(selected), missing_or_invalid_ns=missing,
                fully_measured_frames=full,
                fully_measured_throughout=(full == len(stamps)) if stamps and not missing else None,
                frames_with_cells={k: sum(v[k] > 0 for v in selected) for k in FIELDS},
                max_cells={k: max((v[k] for v in selected), default=None) for k in FIELDS})


def passage(poses, stamps, gate, dimensions, counts, valid):
    left, right, entry, exit_y = gate
    a, b = dimensions['length_m']/2, dimensions['width_m']/2
    closest = min((entry_distance(p, a, b, gate), i) for i, p in enumerate(poses))
    first_entry = first_centre = first_pass = None
    before = active = centre = None
    min_margin = best = None
    rejected = 0
    attempts = []
    for i, (x, y, yaw) in enumerate(poses):
        hx, hy = half_extents(yaw, a, b)
        if y+hy < entry-EPS:
            # A complete withdrawal cancels the current attempt.
            if active is not None:
                attempts.append(dict(entry_ns=stamps[active], withdrew_ns=stamps[i]))
            before, active, centre, min_margin = i, None, None, None
            continue
        if before is None:
            continue
        margin = interval_margin(poses[i-1], poses[i], a, b, gate)
        if margin is not None:
            min_margin = margin if min_margin is None else min(min_margin, margin)
            if margin <= EPS:
                rejected += 1
                if active is not None:
                    attempts.append(dict(entry_ns=stamps[active], unverified_ns=stamps[i]))
                # Entry from the side or insufficient clearance: must first
                # return completely to the approach side before retrying.
                before = active = centre = None
                continue
        if active is None and y+hy > entry+EPS and y-hy < exit_y-EPS:
            if min(x-hx-left, right-x-hx) <= EPS:
                before = None
                continue
            active = i
            if first_entry is None:
                first_entry = stamps[i]
        if active is not None and entry <= y <= exit_y and centre is None:
            centre = i
            if first_centre is None:
                first_centre = stamps[i]
        if active is not None:
            best = (active, i, min_margin)
        if y-hy > exit_y+EPS:
            if centre is not None and min_margin is not None and min_margin > EPS:
                first_pass = dict(before_ns=stamps[before], entry_ns=stamps[active],
                                  centre_ns=stamps[centre], fully_clear_ns=stamps[i],
                                  exit_clearance_m=y-hy-exit_y, side_margin_lower_bound_m=min_margin,
                                  support=evidence(stamps[active:i+1], counts))
                break
            before = active = centre = None
    x, y, yaw = poses[-1]
    hx, hy = half_extents(yaw, a, b)
    if active is not None and first_pass is None:
        attempts.append(dict(entry_ns=stamps[active], ended_in_opening_ns=stamps[-1]))
    return dict(length_m=2*a, width_m=2*b, entered=(first_entry is not None) if valid else None,
                passed=(first_pass is not None) if valid else None,
                first_entry_ns=first_entry if valid else None, first_centre_inside_ns=first_centre if valid else None,
                verified_passage=first_pass if valid else None,
                rejected_approaches=rejected, incomplete_attempts=attempts,
                last_overlap_min_side_margin_m=best[2] if valid and best else None,
                last_overlap_support=evidence(stamps[best[0]:best[1]+1], counts) if valid and best else None,
                min_recorded_box_to_entry_m=closest[0], closest_stamp_ns=stamps[closest[1]],
                final_rear_beyond_exit_m=y-hy-exit_y,
                final_side_clearance_m=[x-hx-left, right-x-hx])


def assess(path):
    fixture = json.loads(Path(__file__).with_name('geometry.json').read_text())
    gate = (*fixture['opening']['x_m'], *fixture['opening']['y_m'])
    goal = fixture['terminal_xyyaw']
    trace_bytes = (path / 'trajectory.jsonl').read_bytes()
    audit_bytes = (path / 'audit.jsonl').read_bytes()
    sweep = json.loads((path / 'sweep.json').read_text())
    trace = [json.loads(line) for line in trace_bytes.splitlines() if line.strip()]
    if len(trace) < 2:
        raise ValueError('need at least two entity readbacks')
    stamps = [q['stamp_ns'] for q in trace]
    poses = [(q['x'], q['y'], q['yaw']) for q in trace]
    issues = []
    for i, (t, p, row) in enumerate(zip(stamps, poses, trace)):
        if not all(math.isfinite(v) for v in (*p, row['z'])) or type(t) is not int:
            raise ValueError('nonfinite pose or invalid stamp')
        if (not all(math.isfinite(v) for v in row['odom_xyyaw']) or
                abs(row['z']-fixture['floor_z_m']) > 1.e-6 or max(errors(p, row['odom_xyyaw'])) > 1.e-6):
            issues.append([t, 'floor_or_odometry_mismatch'])
        if i == 0:
            if t != STEP or max(errors(p, (0., 0., 0.))) > 1.e-6:
                issues.append([t, 'missing_origin'])
            continue
        d, w = errors(poses[i-1], p)
        if t-stamps[i-1] != STEP or d > .100001 or w > math.pi/20+1.e-6 or min(d, w) > 1.e-6:
            issues.append([t, 'gap_or_invalid_motion'])
        x, y, yaw = poses[i-1]
        dist, angle = row['signed_m'], row['turn_rad']
        predicted = (x+dist*math.cos(yaw), y+dist*math.sin(yaw), yaw+angle)
        if not math.isfinite(dist+angle) or max(errors(predicted, p)) > 1.e-6:
            issues.append([t, 'command_readback_mismatch'])

    nav = [row['result'] for line in audit_bytes.splitlines() if line.strip()
           and (row := json.loads(line)).get('topic') == 'navigation_status']
    repeats = {t for t, n in Counter(r['stamp_ns'] for r in nav).items() if n > 1}
    by_stamp = {r['stamp_ns']: r for r in nav}
    counts, goals, at_goal = {}, [], []
    for t, p in zip(stamps, poses):
        r = by_stamp.get(t)
        if not r or t in repeats or r.get('map_ns') != t or r.get('plan_ns') != t:
            continue
        if (not r.get('measured_pose') or not all(math.isfinite(v) for v in r['measured_pose'][:3])
                or max(errors(p, r['measured_pose'])) > 1.e-6):
            continue
        target = r.get('requested_goal') or r.get('final_goal')
        if target is not None:
            goals.append((t, target))
            if (max(errors(target, goal)) <= 1.e-5 and r.get('at_final_goal') is True
                    and r.get('ok') is True and t in stamps[-2:]):
                at_goal.append(t)
        v = {k: r.get('executed_'+k+'_cells') for k in FIELDS}
        if (all(type(n) is int and n >= 0 for n in v.values()) and v['support'] > 0 and
                v['support'] == v['measured']+v['prior']+v['unsupported']
                and v['expired_prior'] <= v['prior'] and v['hard'] <= v['support']):
            counts[t] = v

    same_trace = sweep.get('trajectory_sha256') == sha256(trace_bytes).hexdigest()
    same_mesh = sweep.get('mesh_sha256') == fixture['mesh_sha256']
    bound = (same_trace and same_mesh and sweep.get('poses') == len(trace)
             and sweep.get('checked_stamp_range_ns') == [stamps[0], stamps[-1]])
    body, floor = sweep.get('envelope', {}), sweep.get('ground', {})
    sweep_valid = (bound and not issues and body.get('length_m') == .93 and body.get('width_m') == .70
                   and body.get('z_m') == [.005, 1.] and body.get('intervals', 0) >= len(trace)-1)
    clearance = body.get('flagged_intervals') == 0 if sweep_valid else None
    ground_ok = (floor.get('missing') == 0 and floor.get('height_flags') == 0
                 if bound and not issues and floor.get('probes', 0) > 0 else None)
    gap = {label: passage(poses, stamps, gate, dims, counts, bound and not issues)
           for label, dims in fixture['envelopes'].items()}
    left, right, entry, _ = gate
    closest, ct = min((math.hypot(max(left-x, 0., x-right), y-entry), t)
                      for (x, y, _), t in zip(poses, stamps))
    near_goal, gt = min((errors(p, goal)[0], t) for p, t in zip(poses, stamps))
    d, w = errors(poses[-1], goal)
    correct_goal = bool(goals) and max(errors(goals[-1][1], goal)) <= 1.e-5
    stopped = (all(r['state'] == 'reached' and abs(r['signed_m']) < 1.e-6 and abs(r['turn_rad']) < 1.e-6
                   for r in trace[-2:]) and max(errors(poses[-1], poses[-2])) < 1.e-6
               and stamps[-1]-stamps[-2] == STEP)
    arrived = (correct_goal and bool(at_goal) and stopped and d <= POS and w <= ANG)
    return dict(run=path.name, trajectory_sha256=sha256(trace_bytes).hexdigest(),
                audit_sha256=sha256(audit_bytes).hexdigest(), poses=len(trace),
                stamp_range_ns=[stamps[0], stamps[-1]], trajectory_issues=issues,
                entry_x_m=[left, right], entry_y_m=entry, exit_y_m=gate[3],
                minimum_recorded_centre_to_entry_m=closest, closest_entry_ns=ct,
                passage=gap,
                scene_sweep=dict(trajectory_hash_matches=same_trace, indoor_mesh_matches=same_mesh,
                                 bound_to_run=bound, continuous_body_clear=clearance,
                                 sampled_wheel_support_ok=ground_ok, envelope=body, ground=floor),
                executed_support=evidence(stamps, counts), duplicate_navigation_ns=sorted(repeats),
                arrival=dict(expected_xyyaw=goal, last_audited_goal=goals[-1][1] if goals else None,
                             target_matches=correct_goal, last_xyyaw=poses[-1], position_error_m=d,
                             yaw_error_rad=w, minimum_recorded_goal_distance_m=near_goal,
                             closest_goal_ns=gt, two_stationary_reached_frames=stopped,
                             audited_at_expected_goal_ns=at_goal, position_tolerance_m=POS,
                             yaw_tolerance_rad=ANG, confirmed=arrived if bound and not issues else None),
                scope='Closest distances use recorded poses. Passage requires ordered readbacks '
                      'and continuous lateral clearance. False means no verified crossing. '
                      'Null means missing or invalid evidence. The mesh check covers the body only. '
                      'Support counts come from same-stamp executed sweeps, not from geometry.')


if __name__ == '__main__':
    try:
        if len(sys.argv) != 2:
            raise ValueError('usage: python3 -B check_passage.py RUN_DIR')
        print(json.dumps(assess(Path(sys.argv[1])), indent=2, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError, IndexError, OverflowError) as exc:
        print(json.dumps({'error': str(exc), 'verified': None}))
        sys.exit(2)
