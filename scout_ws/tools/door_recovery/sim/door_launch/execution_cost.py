"""Classify real 100 ms action readbacks by the decisions that dispatched them."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
import json
import math

p=ArgumentParser()
p.add_argument('folder',type=Path)
p.add_argument('--running-trace',type=Path)
cfg=p.parse_args()
folder=cfg.folder
trace=cfg.running_trace or folder/'trajectory.jsonl'
body={q['source_version']:q for q in map(json.loads,trace.read_bytes().split(b'\n')[:-1]) if q['source_version'] is not None}
nav=[r['result'] for r in map(json.loads,(folder/'audit.jsonl').read_bytes().split(b'\n')[:-1]) if r['topic']=='navigation_status']
if (folder/'receipts.jsonl').is_file():
    nav=[x['result'] for x in map(json.loads,(folder/'receipts.jsonl').open())]
assert all(q['stamp_ns']==q['version']*100000000 for q in nav)
groups=[]
for i,r in enumerate(nav,1):
    if r['version']!=i or r['version'] not in body:
        break
    q=body[r['version']]
    assert q['nav_ack_ns']==r['stamp_ns']==q['stamp_ns']-100000000
    if r['status']!='revalidated':
        if not groups or r['ok'] or groups[-1]['ok'] or r['status']!=groups[-1]['status']:
            groups.append(dict(first=r['version'],status=r['status'],ok=r['ok'],source=r['prefix_source'],
                          start=r['measured_pose'][:3],objective=r['intermediate_target'] or r['requested_goal'],
                          signed_path_m=0.,travel_m=0.,yaw_total_rad=0.,yaw_signed_rad=0.,ticks=Counter()))
    g=groups[-1]
    d,a=q['signed_m'],q['turn_rad']
    assert not (d and a)
    k='forward' if d>0 else 'reverse' if d<0 else 'turn' if a else 'stationary'
    g['ticks'][k]+=1
    g['last']=r['version']
    g['end']=[q['x'],q['y'],q['yaw']]
    g['signed_path_m']+=d
    g['travel_m']+=abs(d)
    g['yaw_total_rad']+=abs(a)
    g['yaw_signed_rad']+=a
for g in groups:
    g['time_s']=round(.1*sum(g['ticks'].values()),2)
    g['centre_distance_m']=math.dist(g['start'][:2],g['end'][:2])
    g['end_at_objective']=(math.dist(g['objective'][:2],g['end'][:2])<1.e-6 and
                       abs(math.remainder(g['objective'][2]-g['end'][2],math.tau))<1.e-6)
    g['opposite_turns_rad']=g['yaw_total_rad']-abs(g['yaw_signed_rad'])
tot=sum((g['ticks'] for g in groups),Counter())
print(json.dumps(dict(continuous_confirmed_steps=sum(tot.values()),ticks=tot,sim_seconds=.1*sum(tot.values()),
    distance_m=sum(g['travel_m'] for g in groups),rotation_rad=sum(g['yaw_total_rad'] for g in groups),
    opposite_turns_rad=sum(g['opposite_turns_rad'] for g in groups),
    complete_legs=sum(g['ok'] and g['end_at_objective'] for g in groups),groups=groups,
    scope='Only the consecutive prefix from actual Gazebo readbacks is included. Opposite turn magnitude is total rotation minus net signed magnitude in each leg. This does not certify a faster feasible path.'),indent=2))
