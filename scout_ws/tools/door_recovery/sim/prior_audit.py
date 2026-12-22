#!/usr/bin/env python3
"""Offline only. Run with python3 -B prior_audit.py from any directory.

Use the queried Gazebo body pose for geometry. Join navigation_status by
observation stamp, never by the preceding plan that ordered the motion.
No ROS or project imports, no scene mesh, no archived future observations.
"""
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parent
L, W, R = .93, .70, 3.
EPS = 1.e-9
TICK = 100_000_000
COUNTS = ('support', 'measured', 'prior', 'hard', 'unsupported', 'expired_prior')


def read_rows(path):
    raw = path.read_bytes()
    return [json.loads(s) for s in raw.splitlines() if s.strip()], sha256(raw).hexdigest()


def geometry(x, y, yaw):
    """Exact extrema over a yawed rectangle, including interior/edge minima."""
    if not all(math.isfinite(q) for q in (x, y, yaw)):
        raise ValueError('invalid body pose')
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = abs(x*c + y*s), abs(y*c - x*s)
    near = math.hypot(max(u - L/2, 0.), max(v - W/2, 0.))
    far = math.hypot(u + L/2, v + W/2)
    return math.hypot(x, y), near, far


def status_counts(trajectory, status):
    t = trajectory['stamp_ns']
    if status['map_ns'] != t or status['plan_ns'] != t:
        raise ValueError('map/plan stamp differs')
    x, y, yaw = status['measured_pose'][:3]
    if (math.hypot(x - trajectory['x'], y - trajectory['y']) > 1.e-6 or
            abs(math.remainder(yaw - trajectory['yaw'], math.tau)) > 1.e-6 or
            not all(math.isfinite(q) for q in (x, y, yaw))):
        raise ValueError('measured_pose differs from Gazebo readback')
    vals = {k: status['executed_' + k + '_cells'] for k in COUNTS}
    if not all(type(n) is int and n >= 0 for n in vals.values()) or vals['support'] == 0:
        raise ValueError('invalid or absent executed counts')
    if (vals['support'] != vals['measured'] + vals['prior'] + vals['unsupported']
            or vals['expired_prior'] > vals['prior'] or vals['hard'] > vals['support']):
        raise ValueError('executed counts do not reconcile')
    if not math.isclose(status['executed_prior_only_m2'], vals['prior'] * .04**2, abs_tol=1.e-8):
        raise ValueError('prior area differs from 4 cm cell count')
    return vals


def inspect(directory):
    trace, tr_hash = read_rows(directory / 'trajectory.jsonl')
    audit, au_hash = read_rows(directory / 'audit.jsonl')
    nav = [row['result'] for row in audit if row.get('topic') == 'navigation_status']
    if not any('executed_support_cells' in n for n in nav):
        return None
    if not trace:
        raise ValueError('no trajectory samples')
    stamps = [row['stamp_ns'] for row in trace]
    if not all(type(t) is int for t in stamps) or any(t <= s for s, t in zip(stamps, stamps[1:])):
        raise ValueError('invalid or non-monotonic trajectory stamps')
    by_time = {s['stamp_ns']: s for s in nav}
    repeats = {t for t, n in Counter(s['stamp_ns'] for s in nav).items() if n > 1}
    gaps = [[p, t] for p, t in zip(stamps, stamps[1:]) if t-p != TICK]
    rows, invalid, missing = [], [], []
    for i, tr in enumerate(trace, 1):
        t = tr['stamp_ns']
        x, y, yaw = tr['x'], tr['y'], tr['yaw']
        radius, near, far = geometry(x, y, yaw)
        region = ('outside' if near > R + EPS else 'partial' if far > R + EPS else 'inside')
        item = dict(frame=i, stamp_ns=t, x=x, y=y, yaw=yaw, centre_m=radius,
                    nearest_m=near, farthest_m=far, region=region, executed=None,
                    all_measured=None)
        rows.append(item)
        if t not in by_time:
            missing.append(t)
            continue
        try:
            if t in repeats:
                raise ValueError('duplicate navigation status')
            counts = status_counts(tr, by_time[t])
        except (KeyError, ValueError, TypeError, IndexError) as ex:
            invalid.append(dict(stamp_ns=t, reason=str(ex)))
            continue
        item['executed'] = counts
        item['all_measured'] = (counts['measured'] == counts['support']
                                and not any(counts[k] for k in COUNTS[2:]))

    matched = [r for r in rows if r['executed'] is not None]
    full = [r for r in matched if r['all_measured']]
    outside = [r for r in rows if r['region'] == 'outside']
    both = [r for r in outside if r['all_measured']]
    first = lambda seq: next(iter(seq), None)
    joins = dict(trajectory_rows=len(rows), navigation_rows=len(nav), reconciled=len(matched),
                 missing_status_ns=missing, invalid=invalid, duplicate_status_ns=sorted(repeats),
                 extra_status_ns=sorted(set(by_time) - set(stamps)), trajectory_gaps_ns=gaps)
    flags = {k: sum(r['executed'][k] > 0 for r in matched) for k in COUNTS}
    maximum = {k: max((r['executed'][k] for r in matched), default=None) for k in COUNTS}
    # Compact per-sample rows enable auditing every join without counting grid
    # cells seen in multiple frames as distinct terrain or new coverage.
    series = [[r['stamp_ns'], *(round(r[k], 9) for k in ('centre_m', 'nearest_m', 'farthest_m')),
               *[(r['executed'] or {}).get(k) for k in COUNTS]] for r in rows]
    return dict(trajectory_sha256=tr_hash, audit_sha256=au_hash, joins=joins,
                max_centre_m=max(r['centre_m'] for r in rows),
                max_nearest_m=max(r['nearest_m'] for r in rows),
                max_farthest_m=max(r['farthest_m'] for r in rows),
                first_partial=first(r for r in rows if r['region'] == 'partial'),
                first_centre_outside=first(r for r in rows if r['centre_m'] > R + EPS),
                first_fully_outside=first(outside), first_all_measured=first(full),
                first_fully_outside_and_all_measured=first(both),
                final_pose=rows[-1], last_reconciled=matched[-1] if matched else None,
                frames_by_region=dict(Counter(r['region'] for r in rows)),
                fully_outside_frames=len(outside), all_measured_frames=len(full),
                fully_outside_and_all_measured_frames=len(both),
                frames_with_nonzero_executed_cells=flags, peak_executed_cells=maximum,
                series=series)


def main():
    trials, skipped = {}, {}
    for directory in sorted(ROOT.iterdir()):
        if (not directory.is_dir() or directory.is_symlink()
                or not any(s in directory.name for s in ('_far', 'explore'))):
            continue
        try:
            result = inspect(directory)
            if result is None:
                skipped[directory.name] = 'no executed support counters'
            else:
                trials[directory.name] = result
        except (OSError, KeyError, IndexError, TypeError, ValueError) as ex:
            skipped[directory.name] = str(ex)
    report = dict(
        geometry=dict(frame='map', origin_m=[0, 0], radius_m=R, length_m=L, width_m=W,
                      outward_tolerance_m=EPS, sampling='Recorded Gazebo poses, no interpolation. '
                      'Partial iff nearest <= radius < farthest. Fully outside iff nearest > radius.'),
        evidence='Same-stamp navigation_status.executed_* is the planner-reported executed sweep '
                 'at the current observation. All measured requires positive total, measured = total, '
                 'zero prior, expired prior, unsupported and hard. Not an independent HT replay. '
                 'Null counts are missing or invalid. Frame counts are not unique terrain coverage.',
        series_columns=['stamp_ns', 'centre_m', 'nearest_m', 'farthest_m',
                        *['executed_' + k + '_cells' for k in COUNTS]],
        trials=trials, skipped=skipped)
    # Keep event records readable, with one compact line per time sample.
    lines = []
    for line in json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2).splitlines():
        if line == '        [':
            lines.append(line)
        elif lines and lines[-1].startswith('        [') and ']' not in lines[-1]:
            lines[-1] += line.strip()
        else:
            lines.append(line)
    ROOT.joinpath('prior_audit.json').write_text('\n'.join(lines) + '\n')
    for name, result in trials.items():
        print(name, 'max centre %.4f m' % result['max_centre_m'],
              'fully outside', result['fully_outside_frames'], 'all measured',
              result['all_measured_frames'], '/', result['joins']['reconciled'],
              'both', result['fully_outside_and_all_measured_frames'])
    for name, reason in skipped.items():
        print(name, 'skipped', reason)
    return int(not trials or any(t['joins']['invalid'] or t['joins']['duplicate_status_ns']
                                 or t['joins']['trajectory_gaps_ns'] for t in trials.values()))


if __name__ == '__main__':
    raise SystemExit(main())
