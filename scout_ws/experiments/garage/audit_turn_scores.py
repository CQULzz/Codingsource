#!/usr/bin/env python3
"""Offline HT evidence for measured Garage steps. No ROS initialization or publishers.

After sourcing Humble and the workspace, prepend the experiment's pinned directory
to PYTHONPATH. Run with python3 -B audit_turn_scores.py RUN CAPTURE [--start V --end V].
Window bounds select source maps, inclusively. Each step ends one observation later.
A successful audit says the input evidence is consistent, not that a mission passed.
"""
import argparse
from collections import Counter, defaultdict
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

import numpy as np
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message, serialize_message
from scout_navigation import lattice, messages, motion, prior

STEP = 100_000_000
MASKS = ('me', 'ph', 'v', 'ob', 'hard', 'fresh', 'expired')
RADIUS = .8
TOPICS = ('ht', 'odom', 'navigation_status', 'path')


def require(ok, text):
    if not ok:
        raise ValueError(text)


def digest(raw):
    return sha256(raw).hexdigest()


def load_run(run):
    paths = ['trajectory.jsonl', 'navigation.jsonl']
    paths.extend(k for k in ('run.json', 'finish.log') if (run / k).is_file())
    raw = {k: (run / k).read_bytes() for k in paths}
    hashes = {k:digest(s) for k,s in raw.items()}
    code = {}
    if 'run.json' in raw:
        meta = json.loads(raw['run.json'])
        require(meta['mode'] == 'navigation' and meta['domain_id'] == 79
                and meta['localhost_only'] is True, 'expected a local Garage navigation recording')
        code = meta['code_sha256']
    modules = {}
    for module in (lattice, messages, motion, prior):
        path = Path(module.__file__).resolve()
        value = digest(path.read_bytes())
        matches = [h for k,h in code.items() if k.endswith('/scout_navigation/' + path.name)]
        if code:
            require(matches == [value], f'wrong navigation module {path.name}, use the pinned PYTHONPATH')
        modules[path.name] = value
    traj = [json.loads(line) for line in raw['trajectory.jsonl'].splitlines()]
    require(len(traj) >= 2 and math.hypot(*traj[0]['odom_xyyaw'][:2]) < 1e-8,
            'missing initial map origin or insufficient observations')
    if 'finish.log' in raw:
        end = json.loads(raw['finish.log'].decode().strip().removeprefix('GARAGE_DONE '))
        require(end['frames'] == len(traj) and end['stamp_ns'] == len(traj)*STEP,
                'finish.log does not cover the trajectory')
    by_stamp = defaultdict(dict)
    for line in raw['navigation.jsonl'].splitlines():
        item = json.loads(line)
        topic = item['topic']
        if topic in TOPICS:
            row = item.get('result', item)
            stamp = row['stamp_ns']
            require(topic not in by_stamp[stamp], f'duplicate {topic} at {stamp}')
            by_stamp[stamp][topic] = row
    require(len(by_stamp) == len(traj), 'trajectory and navigation extent differ')
    events = {}
    for v, row in enumerate(traj, 1):
        t = v*STEP
        require(row['stamp_ns'] == t and set(by_stamp[t]) == set(TOPICS), f'v{v}: missing events')
        ht, od, nav, path = [by_stamp[t][k] for k in TOPICS]
        require(ht['frame'] == od['frame'] == path['frame'] == 'map' and nav['version'] == v
                and nav.get('map_ns', t) == nav['plan_ns'] == t and type(nav['ok']) is bool
                and nav['path_poses'] == path['poses'] and (nav['ok'] or path['poses'] == 0),
                f'v{v}: unmatched map, status or path')
        measured = row['odom_xyyaw']
        require(od['xyz'] == row['odom_xyz'] and od['xyzw'] == row['odom_xyzw']
                and [*od['xyz'][:2], od['yaw']] == measured
                and ('measured_pose' not in nav or measured == nav['measured_pose'][:3])
                and math.dist(od['xyz'], [row['map_x'],row['map_y'],row['z']]) <= 2.e-7
                and abs(math.remainder(row['yaw']-od['yaw'], math.tau)) < 1.e-7,
                f'v{v}: odometry or entity mismatch')
        events[v] = (row, ht, nav)
    return events, hashes, modules


def measured_action(events, v):
    r, _, nav = events[v]
    if v == len(events):
        return None
    q, _, _ = events[v+1]
    x,y,h = r['odom_xyyaw']
    u,w,k = q['odom_xyyaw']
    dx,dy = u-x,w-y
    xy, turn = math.hypot(dx,dy), math.remainder(k-h, math.tau)
    along = dx*math.cos(h) + dy*math.sin(h)
    d, a = q['signed_m'], q['turn_rad']
    require(all(math.isfinite(z) for z in (xy,turn,d,a)) and not (d and a),
            'invalid or combined command')
    ack = q['nav_ack_ns'] == nav['stamp_ns'] and q['source_version'] == v
    require(ack, 'unmatched navigation acknowledgement')
    if d or a:
        require(nav['ok'] and nav['path_poses'] and q['source_plan_ns'] == nav['plan_ns']
                and q['state'] == 'tracking', 'movement without same-version authorization')
    require(abs(turn-a) < 1.e-7, 'turn and measured yaw change differ')
    if d:
        require(d*along > 0 and abs(dx*math.sin(h)-dy*math.cos(h)) < 2.e-6
                and abs(xy-abs(d*math.cos(r['pitch']))) < 2.e-6,
                'signed travel inconsistent with measured displacement')
        signed_xy = math.copysign(xy, along)
        action = 'forward' if along > 0 else 'reverse'
        angle = 0.
    else:
        require(xy <= 2.e-7 and (not a or turn*a > 0), 'pivot or hold has inconsistent odometry')
        signed_xy, angle = 0., turn if a else 0.
        action = 'pivot' if a else 'hold'
    return dict(observed_v=v+1, action=action, signed_xy_m=signed_xy, turn_rad=angle,
                measured_xy_m=xy, measured_delta_yaw_rad=turn, command_surface_m=d,
                command_turn_rad=a, source_plan_ns=q['source_plan_ns'], nav_ack_ns=q['nav_ack_ns'],
                source_version=q['source_version'])


def read_grid(folder, v, ht, record):
    name = f'v{v:03d}_ht_01.cdr.gz'
    require([p.name for p in folder.glob(f'v{v:03d}_ht_*.cdr.gz')] == [name],
            'missing or duplicate HT CDR: ' + name)
    compressed = (folder / name).read_bytes()
    data = gzip.decompress(compressed)
    raw_hash, gz_hash = digest(data), digest(compressed)
    if record is not None:
        require(record['file'] == name and record['stamp_ns'] == v*STEP
                and record['cdr_sha256'] == raw_hash and record['gzip_sha256'] == gz_hash
                and record['cdr_bytes'] == len(data), 'capture digest or metadata differs')
    msg = deserialize_message(data, GridMap)
    # The main independent observer hashes its ROS serialization. DDS padding can differ.
    canonical = digest(serialize_message(msg))
    require(canonical == ht['ht_sha256'], 'HT digest differs from navigation.jsonl')
    p = messages.decode_grid(msg)
    cx, cy, resolution = p['xy']
    centre = (round(cx/lattice.S), round(cy/lattice.S))
    require(p['ns'] == v*STEP and msg.header.frame_id == 'map' and list(msg.layers) == ht['layers']
            and [cx,cy,msg.info.pose.position.z] == ht['center'] and resolution == ht['resolution']
            and abs(resolution-lattice.S) < 1.e-8
            and math.dist((cx,cy), tuple(c*lattice.S for c in centre)) < 1.e-7, 'HT header or centre mismatch')
    for key in MASKS:
        require(key in p and (key not in ht or int(p[key].sum()) == ht[key]), 'bad mask: ' + key)
    require(not np.any(p['me'] & (~p['ph'] | p['ob'] | ~np.isfinite(p['h'])))
            and not np.any(p['hard'] & ~p['ob']) and not np.any(p['fresh'] & ~p['me'])
            and not np.any(p['expired'] & (p['ob'] | p['me'])), 'contradictory support masks')
    valid = p['v'] & p['ph'] & ~p['ob']
    s = p['s']
    require(np.array_equal(np.isfinite(s).all(axis=0), valid) and np.isnan(s[:,~valid]).all()
            and np.all((s[:,valid] >= 0) & (s[:,valid] <= 1))
            and int(valid.sum()) == ht['all_eight_valid'], 'score validity, NaN or range mismatch')
    for name in ('slope_x', 'slope_y', 'plane_valid'):
        layer = msg.data[msg.layers.index(name)]
        require(layer.layout == msg.data[msg.layers.index('me')].layout, 'slope layout mismatch')
        p[name] = np.asarray(layer.data, dtype=np.float32).reshape(241,241).T
    require(np.all((p['plane_valid'] == 0) | (p['plane_valid'] == 1))
            and not np.any(p['me'] & ((p['plane_valid'] != 1) | ~np.isfinite(p['slope_x'])
                                     | ~np.isfinite(p['slope_y']))), 'invalid measured slope transport')
    return p, centre, dict(raw_cdr_sha256=raw_hash, gzip_sha256=gz_hash, main_ht_sha256=canonical,
                           valid_eight_cells=int(valid.sum()), nan_per_channel=int((~valid).sum()))


def offsets(centre, cells):
    ij = np.asarray(cells, dtype=int).reshape(-1,2)
    idx = np.asarray(centre)+120-ij
    return idx[:,0],idx[:,1],np.all((idx >= 0) & (idx <= 240), axis=1)


def raw_support(p, centre, cells, zone):
    ordered = sorted(cells)
    x,y,valid = offsets(centre,ordered)
    masks = {k:p[k][x[valid],y[valid]] for k in MASKS}
    unmeasured = ~masks['me'] & ~masks['ob']
    inside = np.array([q in zone for q in ordered],dtype=bool)[valid]
    def examples(mask):
        ids = np.flatnonzero(valid)[np.flatnonzero(mask)[:3]]
        return [ordered[i] for i in ids]
    return dict(cells=len(ordered), outside_grid=int((~valid).sum()),
                **{k:int(m.sum()) for k,m in masks.items()},
                unknown_no_me_or_ob=int(unmeasured.sum()),
                unknown_inside_fixed_disk=int((unmeasured & inside).sum()),
                unknown_outside_fixed_disk=int((unmeasured & ~inside).sum()),
                hard_examples_ij=examples(masks['hard']),
                other_ob_examples_ij=examples(masks['ob'] & ~masks['hard']),
                uncovered_examples_ij=examples(unmeasured & ~inside))


def local_plane(p, centre, row):
    x,y,h = row['odom_xyyaw']
    # A measured point in a nearby cell may be off the vehicle's actual tyre patch.
    gx = (centre[0]+120-np.arange(241))*lattice.S-x
    gy = (centre[1]+120-np.arange(241))*lattice.S-y
    near = gx[:,None]**2+gy[None,:]**2 <= RADIUS**2
    used = near & p['me'] & (p['plane_valid'] == 1)
    out = dict(radius_m=RADIUS, measured_plane_cells=int(used.sum()),
               entity_roll_pitch_deg=[math.degrees(row[k]) for k in ('roll','pitch')])
    if np.any(used):
        a,b = (float(np.median(p[k][used])) for k in ('slope_x','slope_y'))
        f,l = a*math.cos(h)+b*math.sin(h), -a*math.sin(h)+b*math.cos(h)
        roll,pitch = math.atan2(l,math.hypot(1.,f)), -math.atan(f)
        out.update(median_gradient_xy=[a,b], projected_roll_pitch_deg=list(map(math.degrees,(roll,pitch))),
                   projected_minus_entity_deg=[math.degrees(roll-row['roll']),math.degrees(pitch-row['pitch'])])
    return out


def candidate(p, centre, key, zone, history):
    i,j,k,z = key
    base = motion.centre(key)
    x,y = centre[0]+120-i,centre[1]+120-j
    require(0 <= x <= 240 and 0 <= y <= 240, 'candidate outside HT crop')
    score = float(p['s'][k,x,y])
    threshold = z/100.
    previous = history.get((i,j,k))
    valid = math.isfinite(score)
    masks = {name:bool(p[name][x,y]) for name in MASKS}
    cx,cy = centre[0]+120-base[0],centre[1]+120-base[1]
    require(0 <= cx <= 240 and 0 <= cy <= 240, 'reader centre outside HT crop')
    why = None if valid else ('hard' if masks['hard'] else 'other_ob' if masks['ob'] else
                              'no_ph' if not masks['ph'] else 'invalid_v')
    return dict(front_ij=[i,j], centre_ij=base, channel='s'+str(k), threshold=threshold,
                raw_score=score if valid else None, raw_nan=not valid, masks=masks,
                centre_masks={name:bool(p[name][cx,cy]) for name in MASKS},
                raw_missing_mask=why,
                raw_margin=score-threshold if valid else None,
                raw_result=('unknown' if not valid else 'below' if score<threshold else 'at_or_above'),
                both_cells_in_fixed_disk=(i,j) in zone and base in zone,
                previous_minimum_in_window=previous,
                previous_below_threshold_in_window=bool(previous and previous['score'] < threshold))


def update_history(p, centre, v, keys, history):
    if not keys:
        return
    x,y,visible = offsets(centre, [q[:2] for q in keys])
    for n in np.flatnonzero(visible):
        key = keys[n]
        value = float(p['s'][key[2],x[n],y[n]])
        if math.isfinite(value) and (key not in history or value < history[key]['score']):
            history[key] = dict(score=value, version=v)


def receipt(status, prefix):
    return {k[len(prefix):]:value for k,value in status.items()
            if k.startswith(prefix) and k.endswith('_cells')}


def action_summary(frames):
    reads = [item for frame in frames for item in frame['candidate_readers']]
    margins = [item['raw_margin'] for item in reads if item['raw_margin'] is not None]
    return dict(source_maps=len(frames), candidates=len(reads),
                raw_results=dict(Counter(item['raw_result'] for item in reads)),
                missing_masks=dict(Counter(item['raw_missing_mask'] for item in reads if item['raw_nan'])),
                unknown_outside_fixed_disk=sum(item['raw_nan'] and not item['both_cells_in_fixed_disk']
                                               for item in reads),
                minimum_finite_raw_margin=min(margins,default=None),
                maps_with_plan_prior_readers=sum(bool(f['plan_receipt']['prior_gates']) for f in frames),
                maps_with_unknown_body=sum(bool(f['raw_body']['unknown_no_me_or_ob']) for f in frames),
                maps_with_obstacle_body=sum(bool(f['raw_body']['ob']) for f in frames),
                maps_with_hard_body=sum(bool(f['raw_body']['hard']) for f in frames))


def inspect(run, capture, start=1, end=None):
    events, hashes, modules = load_run(run)
    end = len(events) if end is None else end
    require(1 <= start <= end <= len(events), 'invalid inclusive source window')
    complete = start == 1 and end == len(events)
    journal = capture / 'records.jsonl'
    records = {}
    if journal.is_file():
        raw = journal.read_bytes()
        hashes['capture/records.jsonl'] = digest(raw)
        if (capture/'summary.json').is_file():
            summary_raw = (capture/'summary.json').read_bytes()
            summary = json.loads(summary_raw)
            hashes['capture/summary.json'] = digest(summary_raw)
            require(summary['records_sha256'] == digest(raw) and len(raw.splitlines()) == summary['samples'],
                    'changed capture journal')
            if complete:
                require(summary['ok'] and summary.get('frames',len(events)) == len(events),
                        'capture did not close cleanly or covers a different extent')
        for line in raw.splitlines():
            r = json.loads(line)
            if r['topic'] == 'ht' and start <= r['version'] <= end:
                require(r['version'] not in records, 'duplicate HT journal entry')
                records[r['version']] = r
        require(set(records) == set(range(start,end+1)), 'incomplete HT journal for source window')
    zone = prior.zone((0.,0.),(-75,-75),(151,151))
    require(len(zone) == 17393, 'unexpected fixed disk size')
    steps, tracked = {}, set()
    for v in range(start,end+1):
        row,_,nav = events[v]
        require(nav.get('prior_cells',len(zone)) == len(zone), f'v{v}: unexpected prior size')
        movement = measured_action(events,v)
        command = (movement['signed_xy_m'],movement['turn_rad']) if movement else (0.,0.)
        body,keys = motion.geometry((0.,0.),(*row['odom_xyyaw'],0),command)
        steps[v] = movement,body,keys
        tracked.update(key[:3] for key in keys)
    history,frames = {},[]
    groups = defaultdict(list)
    tracked = sorted(tracked)
    actions,results,channels = Counter(),Counter(),Counter()
    unknown_outside,hard,low_before = [],[],[]
    for v,(movement,body,keys) in steps.items():
        row,ht,nav = events[v]
        try:
            p,centre,transport = read_grid(capture,v,ht,records.get(v))
            require(max(abs(t-q*lattice.S) for t,q in zip(row['odom_xyyaw'][:2],centre)) <= .02001,
                    'HT centre detached from odometry')
            reads = [candidate(p,centre,key,zone,history) for key in sorted(keys)]
            support = raw_support(p,centre,body,zone)
            required = body | {k[:2] for k in keys} | {motion.centre(k) for k in keys}
            combined = raw_support(p,centre,required,zone)
            require(combined['outside_grid'] == 0, 'support geometry outside HT crop')
            local = local_plane(p,centre,row)
            update_history(p,centre,v,tracked,history)
        except Exception as exc:
            raise ValueError(f'v{v}: {exc}') from exc
        action = movement['action'] if movement else 'terminal_observation'
        actions[action] += 1
        results.update(r['raw_result'] for r in reads)
        channels.update(r['channel'] for r in reads)
        if combined['unknown_outside_fixed_disk']:
            unknown_outside.append(v)
        if combined['hard']:
            hard.append(v)
        if any(r['previous_below_threshold_in_window'] for r in reads):
            low_before.append(v)
        fields = ('status','ok','plan_ns','prior_cells','prior_checks','directional_gates',
                  'prior_gates','scored_gates','gate_margin','prefix_source','why','terminal_reason')
        frames.append(dict(source_v=v,stamp_ns=nav['stamp_ns'],grid_centre_ij=centre,transport=transport,
                           movement=movement, raw_body=support, raw_body_front_and_centre=combined,
                           candidate_readers=reads, nearby_plane=local,
                           plan_receipt={k:nav.get(k) for k in fields},
                           plan_support_receipt=receipt(nav,'swept_'),
                           executed_support_receipt_next=(receipt(events[v+1][2],'executed_')
                                                          if movement else None)))
        groups[action].append(frames[-1])
    return dict(ok=True, run=run.name, capture=capture.name, full_run=complete, run_frames=len(events),
                source_v_inclusive=[start,end], source_maps=len(frames),
                measured_intervals=sum(s['movement'] is not None for s in frames),
                history_from_v=start, prior_history_unavailable=start != 1,
                input_sha256=hashes, module_sha256=modules, capture_journal_checked=journal.is_file(),
                actions=dict(actions), raw_candidate_results=dict(results), channels=dict(channels),
                by_action={action:action_summary(rows) for action,rows in groups.items()},
                source_versions_with_raw_hard=hard, source_versions_with_raw_unknown_outside_disk=unknown_outside,
                source_versions_with_earlier_low_in_window=low_before,
                scope=('Offline continuous geometry from map odometry. Candidate front cells do not identify '
                       'actual planner accesses. Raw unknown means absent current evidence. The fixed disk is '
                       'geometric eligibility only. Earlier minima cover selected source maps only and do not '
                       'reconstruct internal vetoes. Navigation gate counts describe the whole source plan. '
                       'Executed support is reported on the following map. Nearby plane medians are diagnostic. '
                       'The terminal observation has no successor. Audit success does not certify passage.'),
                frames=frames)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path)
    cli.add_argument('capture',type=Path)
    cli.add_argument('--start',type=int,default=1)
    cli.add_argument('--end',type=int)
    args = cli.parse_args()
    try:
        result = inspect(args.run,args.capture,args.start,args.end)
        text = json.dumps(result,ensure_ascii=False,allow_nan=False,separators=(',',':'))
    except Exception as exc:
        print(json.dumps(dict(ok=False,error=f'{type(exc).__name__}: {exc}'),ensure_ascii=False))
        return 2
    print(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
