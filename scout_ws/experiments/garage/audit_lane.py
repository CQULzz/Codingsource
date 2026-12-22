#!/usr/bin/env python3
"""Compare actual opposite forward steps and their contemporaneous front gates.

Consumes closed records only. An off-centre step or a pivot is never recast as
a 4 cm forward transit. Missing/unqualified scores cannot establish a pairing.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import numpy as np

from audit_direction import load
from audit_navigation import require
from lane import RECORD, MASKS, decode


def flags(row, key):
    return ((row['flags'] >> MASKS.index(key)) & 1).astype(bool)


def describe(root):
    result, poses, stamps, rows, nav, hashes = load(root)
    meta = json.loads((root/'run.json').read_text())
    require(meta['arguments']['direction_audit'] == 'true', 'no lane recorder')
    raw = (root/'lane.bin').read_bytes()
    hashes['lane.bin'] = sha256(raw).hexdigest()
    require(len(raw) == RECORD.itemsize * len(stamps), 'incomplete lane records')
    events = [json.loads(s) for s in (root/'navigation.jsonl').read_bytes().splitlines()]
    ht = [r for r in events if r['topic'] == 'ht']
    paths = {r['stamp_ns']: r for r in events if r['topic'] == 'path'}
    sign = 1 if result['target'][1] > 0 else -1
    start = 0 if sign == 1 else 250
    heading = sign*math.pi/2
    require(math.dist(poses[0,:2], (40.,39.+start*.04)) < 1.e-6 and
            math.dist(result['target'], (0.,sign*10.,heading)) < 1.e-6, 'unexpected mission')
    veto, hard, low, first_low = set(), set(), {}, {}
    steps, excluded = [], Counter()
    eligible_sets = {k: set() for k in ('seen', 'direct_494', 'four_scored', 'four_allowed')}
    first_rejection = None
    # World register is a translation applied offline. j=0 is the south
    # origin. Packet columns are already ordered by increasing local y.
    prefix_in_view = True
    for i, (event, stamp, status) in enumerate(zip(ht, stamps, nav, strict=True)):
        require(event['stamp_ns'] == stamp, 'out-of-order GridMaps')
        packet = decode(raw[i*RECORD.itemsize:(i+1)*RECORD.itemsize], event)
        require(packet['in_view'] == int(abs(int(packet['centre_ij'][0])) <= 111), 'bad lane window')
        if not packet['in_view']:
            prefix_in_view = False
            excluded['outside_recorded_strip'] += 1
            continue
        origin = int(packet['centre_ij'][1])+start-120
        def keys(mask):
            u,v = np.where(mask)
            return zip((u-9).tolist(), (v+origin).tolist())
        me, ph, valid, ob, fresh = [flags(packet, name) for name in ('me','ph','v','ob','fresh')]
        hard.update(keys(flags(packet, 'hard')))
        veto.difference_update(keys(fresh))
        veto.update(keys(ob))
        veto.update(hard)
        good = (ph & valid & ~ob)[9]
        plane = flags(packet, 'plane_valid')[9]
        require(np.all(plane[me[9]]) and np.isfinite(packet['h'][me[9]]).all() and
                np.isfinite(packet['slope_y'][me[9]]).all(), 'missing plane on measured strip')
        for band in (2,6):
            score = packet['s'+str(band)]
            require(np.array_equal(np.isfinite(score), good) and np.all(
                (score[good]>=0.) & (score[good]<=1.)), 'score mask mismatch')
            for col in np.flatnonzero(good & (score < .65)):
                key = (int(col)+origin,band)
                if key not in low or score[col] < low[key][0]:
                    low[key] = (float(score[col]),stamp)
                if score[col] < .50:
                    first_low.setdefault(key, stamp)
        def read_gates(j):
            gates = {}
            for band, cells in ((2,(j+12,j+13)),(6,(j-12,j-11))):
                values = []
                for y in cells:
                    k = y-origin
                    score = (float(packet[f's{band}'][k]) if good[k] and me[9,k] else None)
                    values.append(dict(y=y, score=score, fresh=bool(fresh[9,k]),
                                       lowest_below_065=low.get((y,band)),
                                       first_below_050_ns=first_low.get((y,band))))
                gates['s'+str(band)] = values
            return gates
        def eligible(group):
            return all(g['score'] is not None for g in group)
        def passes(group):
            return eligible(group) and all(g['score'] >= .50 and
                g['first_below_050_ns'] is None for g in group)
        # Count each distinct 4 cm segment once per run, even when stationary.
        # These opportunities are kept separate from the executed steps.
        veto_grid = np.zeros_like(me)
        for dx,y in veto:
            if origin <= y < origin+241:
                veto_grid[dx+9,y-origin] = True
        direct_mask = me & ~veto_grid
        for j in range(max(93,origin+12), min(157,origin+228)):
            k = j-origin
            if not me[9,k:k+2].all():
                continue
            eligible_sets['seen'].add(j)
            if not direct_mask[:,k-12:k+14].all() or not prefix_in_view:
                continue
            eligible_sets['direct_494'].add(j)
            fronts = read_gates(j)
            if all(eligible(g) for g in fronts.values()):
                eligible_sets['four_scored'].add(j)
                if all(passes(g) for g in fronts.values()):
                    eligible_sets['four_allowed'].add(j)
        if not status['ok'] and first_rejection is None:
            now = (float(poses[i,1])-39.)/.04
            centre = round(now)
            first_rejection = dict(stamp_ns=stamp, reason=status['status'], stats=status.get('stats'),
                                   x_offset_m=float(poses[i,0])-40., y_cell=now)
            j = centre if sign == 1 else centre-1
            if (abs(poses[i,0]-40.)<1.e-6 and abs(now-centre)<1.e-6 and 12<=j-origin<=227
                    and abs(math.remainder(poses[i,5]-heading,math.tau))<1.e-6):
                k = j-origin
                first_rejection['unexecuted_adjacent_segment'] = dict(j=j, gates=read_gates(j),
                    direct=int(direct_mask[:,k-12:k+14].sum()), veto=int(veto_grid[:,k-12:k+14].sum()))
        if i+1 == len(nav):
            break
        motion = rows[i+1]
        if motion['signed_m'] <= 0. or motion['turn_rad']:
            excluded['hold_reverse_or_pivot'] += 1
            continue
        a, b = poses[i:i+2]
        j = round((min(a[1], b[1])-39.)/.04)
        if not 93 <= j < 157:
            excluded['outside_middle'] += 1
            continue
        centre0, centre1 = ((j,j+1) if sign == 1 else (j+1,j))
        if any(abs(p[0]-40.) > 1.e-6 or abs(p[1]-39.-c*.04) > 1.e-6 or
               abs(math.remainder(p[5]-heading, math.tau)) > 1.e-6
               for p,c in ((a,centre0),(b,centre1))):
            excluded['not_matching_one_cell'] += 1
            continue
        path = paths[stamp]
        require(status['ok'] and status['word'].startswith('F') and motion['source_plan_ns'] == stamp
                and motion['source_version'] == status['version'] and motion['nav_ack_ns'] == stamp
                and math.dist(path['start'][:2], rows[i]['odom_xyz'][:2]) < 1.e-6
                and math.dist(path['next_xy'], motion['odom_xyz'][:2]) < 1.e-6
                and abs(math.remainder(path['next_yaw']-heading,math.tau)) < 1.e-6,
                'unmatched first authorized arc')
        left = j-12-origin
        require(0 <= left and left+26 <= 241, 'sweep outside recorded grid')
        direct = int(direct_mask[:,left:left+26].sum())
        conflicts = sum((dx,y) in veto for dx in range(-9,10) for y in range(j-12,j+14))
        gates = read_gates(j)
        travelled = 's2' if sign == 1 else 's6'
        complete = direct == 494 and not conflicts and prefix_in_view
        swept = nav[i+1]
        after = (swept['executed_measured_cells'] == swept['executed_support_cells'] == 494
                 and swept['executed_prior_cells'] == swept['executed_hard_cells'] == 0)
        supported = bool(complete and passes(gates[travelled]) and after and status['prior_gates'] == 0)
        steps.append(dict(j=j, authorized_ns=stamp, observed_ns=stamps[i+1], body_direct=direct,
                          body_veto=conflicts, after_494_direct=after, travel_channel=travelled,
                          centre_dz_dy=packet['slope_y'][j-origin:j-origin+2].astype(float).tolist()
                          if me[9,j-origin:j-origin+2].all() else None,
                          prior_gates_on_plan=status['prior_gates'], gates=gates,
                          actual_supported=supported, both_fronts_current=complete and all(
                              eligible(group) for group in gates.values()),
                          both_fronts_above_threshold=complete and all(passes(group) for group in gates.values())))
    return dict(run=root.name, direction='down' if sign == 1 else 'up', frames=len(nav),
                mission_passed=result['mission_passed'], first_rejection=first_rejection,
                hashes=hashes, source=meta['code_sha256'], excluded=dict(excluded), steps=steps,
                observed_segments={k:sorted(s) for k,s in eligible_sets.items()},
                observed_counts={k:len(s) for k,s in eligible_sets.items()},
                distinct_forward_segments=len({r['j'] for r in steps}),
                verified_actual_segments=len({r['j'] for r in steps if r['actual_supported']}),
                same_map_both_fronts=len({r['j'] for r in steps if r['both_fronts_current']}))


def compare(roots):
    runs = [describe(root) for root in roots]
    result = dict(runs=runs, middle_segments=64,
                  scope='Observed counts use any single matched frame in each arm. Executed counts '
                        'use only exact one-cell forward motions with the preceding acknowledged HT. '
                        'Index j is relative to (40,39) at 4 cm. Every edge spans j to j+1. The '
                        'opposite heading uses a different front on exactly the same body sweep. '
                        'Scores and historical minima are diagnostic. No counterfactual trajectory, '
                        'reconstruction of other gates or causal advantage is inferred.')
    if len(runs) == 1:
        return result
    down, up = sorted(runs, key=lambda r: r['direction'])
    require(down['direction']=='down' and up['direction']=='up' and down['source']==up['source'],
            'need opposite traversals with identical implementation hashes')
    observed = {k:sorted(set(v) & set(up['observed_segments'][k]))
                for k,v in down['observed_segments'].items()}
    def first_by_segment(run):
        steps = {}
        for step in run['steps']:
            steps.setdefault(step['j'], step)
        return steps
    a,b = first_by_segment(down),first_by_segment(up)
    common = sorted(a.keys() & b.keys())
    verified = [j for j in common if a[j]['actual_supported'] and b[j]['actual_supported']]
    four = [j for j in verified if a[j]['both_fronts_current'] and b[j]['both_fronts_current']]
    both = [j for j in four if a[j]['both_fronts_above_threshold'] and b[j]['both_fronts_above_threshold']]
    def gate_min(step,channel):
        return min(g['score'] for g in step['gates'][channel])
    scores = [dict(j=j, down_ns=a[j]['authorized_ns'], up_ns=b[j]['authorized_ns'],
                   down_map_s2=gate_min(a[j],'s2'), down_map_s6=gate_min(a[j],'s6'),
                   up_map_s2=gate_min(b[j],'s2'), up_map_s6=gate_min(b[j],'s6')) for j in four]
    result['pair'] = dict(observed=observed, observed_counts={k:len(v) for k,v in observed.items()},
                          actually_traversed=common, verified_actual=verified,
                          both_fronts_current_in_both_maps=four, both_fronts_above_threshold_in_both_maps=both,
                          counts=dict(traversed=len(common), verified=len(verified),
                                      both_current=len(four), both_above_threshold=len(both)),
                          gate_minima=scores)
    return result


if __name__ == '__main__':
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('run', type=Path)
    cli.add_argument('opposite', type=Path, nargs='?')
    args = cli.parse_args()
    print(json.dumps(compare([p for p in (args.run, args.opposite) if p]),
                     separators=(',',':'), allow_nan=False))
