#!/usr/bin/env python3
"""Verify the remaining straight corridor during a recorded microscopic ingress loop.

The signs, stop and heading come from actual closed records. Limited to the
single-axis, one-cell-wide centre path and one heading's two thresholds.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np

from audit_navigation import require
from lane import MASKS, RECORD, decode


def audit(root):
    ingress = json.loads((root/'ingress.json').read_bytes())
    start = ingress['first_final_route_v']
    require(start and ingress['translations']==0 and ingress['opposite_turn_pairs']>0 and
            ingress['maximum_measured_displacement_m']==0., 'not a stationary yaw alternation')
    raw = (root/'navigation.jsonl').read_bytes()
    require(sha256(raw).hexdigest()==ingress['hashes']['navigation.jsonl'],'different navigation')
    events = [json.loads(line) for line in raw.splitlines()]
    nav = [e['result'] for e in events if e['topic']=='navigation_status']
    ht = [e for e in events if e['topic']=='ht']
    strip = (root/'lane.bin').read_bytes()
    require(len(strip)==len(nav)*RECORD.itemsize, 'incomplete strips')
    sign = 1 if nav[0]['requested_goal'][1]>0 else -1
    channel = 's2' if sign>0 else 's6'
    n = round(sign*nav[start-1]['measured_pose'][1]/.04)
    goal = round(sign*nav[0]['requested_goal'][1]/.04)
    require(goal==250 and 90<n<goal,'unexpected task or stop')
    # Keep the actual start-centred map indices. Mask rows are x=-9..9.
    body = np.arange(n-12,goal+13)*sign
    gates = np.arange(n+12,goal+13)*sign
    veto = np.zeros((19,len(body)),dtype=bool)
    hard = np.zeros_like(veto)
    low = np.ones(len(gates))
    samples = []
    for i,(s,event) in enumerate(zip(nav,ht,strict=True),1):
        require(event['stamp_ns']==s['stamp_ns']==i*100000000,'misaligned map')
        packet = decode(strip[(i-1)*RECORD.itemsize:i*RECORD.itemsize],event)
        require(packet['in_view'],'centre-line history incomplete')
        ix = body+120-int(packet['centre_ij'][1])
        view = (ix>=0)&(ix<=240)
        mask = {key:((packet['flags'][:,ix[view]]>>bit)&1).astype(bool)
                for bit,key in enumerate(MASKS)}
        hard[:,view] |= mask['hard']
        veto[:,view] &= ~mask['fresh']
        veto[:,view] |= mask['ob']|hard[:,view]
        gx = gates+120-int(packet['centre_ij'][1])
        visible = (gx>=0)&(gx<=240)
        scores = packet[channel][gx[visible]].astype(float)
        low[visible] = np.minimum(low[visible],np.where(np.isfinite(scores),scores,1.))
        if i<start:
            continue
        require(s['ok'] and not s['intermediate'] and s['planned_end']==s['requested_goal']
                and s['grid_root'][:3]==[0,sign*n,4 if sign>0 else 12] and
                s['word'].endswith('F'*(goal-n)) and s['word'][:-(goal-n)] in
                ('-R+','+R-','R+','R-','-F+','+F-','F+','F-'), 'unsupported route pattern')
        require(view.all() and visible.all() and mask['me'].all() and not veto.any() and
                not hard.any() and np.isfinite(scores).all() and np.all(low>=.5) and low[0]>=.65,
                'support or historical gate conflict')
        require(np.all(mask['v'][9,24:]) and np.all(mask['ph'][9,24:]) and
                not np.any(mask['ob'][9,24:]),'invalid published score')
        minimum=min(float(scores.min())-.5,float(scores[0])-.65)
        require(minimum==s['gate_margin'] and s['scored_gates']==s['directional_gates']==len(gates)+1 and
                s['prior_gates']==s['swept_prior_cells']==s['swept_unsupported_cells']==s['swept_hard_cells']==0 and
                s['swept_measured_cells']==s['swept_support_cells']==19*len(body),
                'receipt inconsistent with centre-line reconstruction')
        samples.append(dict(v=i,minimum_margin=minimum,minimum_translation=float(scores.min()),
                            pivot_score=float(scores[0]),fresh_cells=int(mask['fresh'].sum())))
    margins=[s['minimum_margin'] for s in samples]
    return dict(ok=True,run=root.name,start_v=start,end_v=len(nav),checked_frames=len(samples),
                channel=channel,body_local_j=[int(body[0]),int(body[-1])],body_cells=19*len(body),
                translation_gates_local_j=[int(gates[0]),int(gates[-1])],translation_gates=len(gates),
                pivot_gate_local_j=int(gates[0]),pivot_threshold=.65,translation_threshold=.50,
                gate_margin_range=[min(margins),max(margins)],all_margins_match=True,
                all_body_cells_direct_without_veto=True,prior_used=False,
                lane_sha256=sha256(strip).hexdigest(),navigation_sha256=sha256(raw).hexdigest(),
                scope='Read-only support and score check on the authorized corridor. The full map, '
                      'unrecorded later waypoints and counterfactual execution cannot be recovered.',
                frames=samples)


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path)
    print(json.dumps(audit(cli.parse_args().run),indent=2,allow_nan=False))
