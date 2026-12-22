#!/usr/bin/env python3
"""Bind a first refusal to raw wire excerpts and its recorded 19-cell strip.

This is a post-run diagnostic. It asks whether straight travel on the centre
column even had the necessary support and scores at the first rejection.
It never infers a failed graph edge or fills an unavailable score.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import numpy as np

from lane import MASKS, RECORD, decode


def inspect(root, log):
    raw = {key: (root/key).read_bytes() for key in ('navigation.jsonl','trajectory.jsonl','lane.bin')}
    source = log.read_bytes()
    nav = [json.loads(s) for s in raw['navigation.jsonl'].splitlines()]
    trajectory = [json.loads(s) for s in raw['trajectory.jsonl'].splitlines()]
    status = [e['result'] for e in nav if e['topic']=='navigation_status']
    ht = [e for e in nav if e['topic']=='ht']
    if len(ht) != len(status) or len(status) != len(trajectory) or len(raw['lane.bin']) != len(ht)*RECORD.itemsize:
        raise ValueError('require closed, complete recordings')
    first = next((i for i,s in enumerate(status) if not s['ok']), None)
    if first is None:
        return dict(first_rejection=None, frames=len(status))
    dest = root / 'first_rejection'
    stamp = (first+1)*100_000_000
    sign = 1 if status[first]['requested_goal'][1] > 0 else -1
    band = 's2' if sign==1 else 's6'
    goal = sign*250
    low, hard, veto = {}, set(), set()
    missing_history = False
    stationary = []
    snapshot = {}
    for i, (msg, state, pose) in enumerate(zip(ht, status, trajectory, strict=True)):
        t = (i+1)*100_000_000
        if not (msg['stamp_ns'] == state['stamp_ns'] == pose['stamp_ns'] == t):
            raise ValueError('unmatched stamps')
        data = raw['lane.bin'][i*RECORD.itemsize:(i+1)*RECORD.itemsize]
        packet = decode(data,msg)
        if i>first:
            stationary.append(not pose['signed_m'] and not pose['turn_rad'])
            continue
        if not packet['in_view']:
            missing_history = True
            continue
        mask = {name:((packet['flags']>>bit)&1).astype(bool) for bit,name in enumerate(MASKS)}
        cy = int(packet['centre_ij'][1])
        start = cy-120
        def cells(m):
            x,y = np.where(m)
            return set(zip((x-9).tolist(), (y+start).tolist()))
        hard.update(cells(mask['hard']))
        veto.difference_update(cells(mask['fresh']))
        veto.update(cells(mask['ob'])|hard)
        valid = (mask['v'] & mask['ph'] & ~mask['ob'])[9]
        score = packet[band]
        if not np.array_equal(np.isfinite(score), valid):
            raise ValueError('invalid front scores')
        for k in np.flatnonzero(valid & (score < .5)):
            low.setdefault(int(k)+start, (t,float(score[k])))
        if i!=first:
            continue
        x,y,yaw = pose['odom_xyyaw']
        root_j = round(y/.04)
        if (abs(x)>1.e-6 or abs(y-root_j*.04)>1.e-6 or
                abs(math.remainder(yaw-sign*math.pi/2,math.tau))>1.e-6 or
                math.dist(state['requested_goal'],[0.,10.*sign,sign*math.pi/2])>1.e-6):
            snapshot = dict(available=False, reason='off-centre, not aligned, or unexpected goal')
            continue
        body = set(range(min(root_j,goal)-12, max(root_j,goal)+13))
        gates = set(range(min(root_j,goal)+sign*12, max(root_j,goal)+sign*12+1))
        window = set(range(start, start+241))
        missing, scores = [], []
        for j in sorted(gates & window):
            k = j-start
            if valid[k] and mask['me'][9,k]:
                scores.append(float(score[k]))
            else:
                missing.append(dict(local_j=j, metre_y=j*.04, offset_in_crop=j-cy,
                                    **{name:int(mask[name][9,k]) for name in MASKS}))
        direct = cells(mask['me'])-veto
        active = {(dx,j) for dx in range(-9,10) for j in body & window}
        snapshot = dict(available=not missing_history, map_centre_j=cy, recorded_j=[start,start+240],
                        root_j=root_j, goal_j=goal, travel_channel=band,
                        required_body_j=[min(body),max(body)], required_body_cells=19*len(body),
                        out_of_crop_body_columns=sorted(body-window), direct=len(active & direct),
                        veto=len(active & veto), hard=len(active & hard),
                        required_gate_j=[min(gates),max(gates)], required_gates=len(gates),
                        out_of_crop_gates=sorted(gates-window), scored=len(scores),
                        min_current_valid_score=min(scores,default=None), missing=missing,
                        first_below_050_by_local_j={j:v for j,v in low.items() if j in gates})
    if missing_history:
        snapshot = dict(available=False, reason='centre strip missing in prefix')
    outputs = {}
    def excerpt(data, accept):
        return b''.join(s for s in data.splitlines(keepends=True) if accept(json.loads(s)))
    outputs['wire.jsonl'] = excerpt(raw['navigation.jsonl'], lambda e:
        abs(e.get('result',e).get('stamp_ns',-1)-stamp)<=100_000_000)
    outputs['motion.jsonl'] = excerpt(raw['trajectory.jsonl'],lambda e:
        abs(e['stamp_ns']-stamp)<=100_000_000)
    outputs['strip.bin'] = raw['lane.bin'][first*RECORD.itemsize:(first+1)*RECORD.itemsize]
    # Match raw GPU and planner lines by simulation timestamp, never by
    # callback wall order. The full per-tick navigation trace stays in place.
    outputs['search.log'] = b''.join(line for line in source.splitlines(keepends=True)
            if any((f' v{k} t={k*100000000} '.encode() in line or
                    f'"ns": {k*100000000},'.encode() in line) for k in range(max(1,first),first+3)))
    if f' v{first+1} t={stamp} '.encode() not in outputs['search.log']:
        raise ValueError('planner log and rejection do not match')
    report = dict(frames=len(ht), stamp_ns=stamp, frame=first+1, original_verdict=status[first]['status'],
                  stats=status[first]['stats'], measured_pose=status[first]['measured_pose'],
                  remaining_m=status[first]['remaining_goal_m'], subsequent_stopped=sum(stationary),
                  subsequent_commands=len(stationary), subsequent_status=dict(Counter(
                      s['status'] for s in status[first+1:])), straight_centreline=snapshot,
                  ht_cdr_sha256=ht[first]['ht_sha256'], strip_sha256=ht[first]['lane_sha256'],
                  retained_complete_ht=(root/f'ht_{stamp}.cdr.gz').is_file(),
                  input_hashes={k:sha256(v).hexdigest() for k,v in {**raw,'process_log':source}.items()},
                  excerpt_hashes={k:sha256(v).hexdigest() for k,v in outputs.items()},
                  scope='Unmodified records and direct 4 cm centreline prerequisites. No inference '
                        'about the contents of the other grid cells, identities of attempted graph '
                        'edges, availability of an alternative route or effect of a larger budget.')
    dest.mkdir(exist_ok=False)
    for name, data in outputs.items():
        (dest/name).write_bytes(data)
    (dest/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('directory',type=Path)
    cli.add_argument('log',type=Path)
    args=cli.parse_args()
    print(json.dumps(inspect(args.directory,args.log), indent=2, allow_nan=False))
