"""Use only dated receipts already linked to an actual simulator step."""
from argparse import ArgumentParser
from pathlib import Path
from math import dist
from collections import Counter
import json

p=ArgumentParser()
p.add_argument('folder',type=Path)
folder=p.parse_args().folder
file=folder/'trajectory.jsonl'
if not file.exists():
    file=Path('/tmp/scout77dev/trials')/folder.name/'feedback/trajectory.jsonl'
trace=[json.loads(b) for b in file.read_bytes().split(b'\n')[:-1]]
nav=[q['source_status'] for q in trace[1:]]
assert all(r and r['version']==i and r['stamp_ns']==i*100000000==q['nav_ack_ns'] for i,(r,q) in enumerate(zip(nav,trace[1:]),1))
events=[]
for i,r in enumerate(nav):
    if r['status']=='revalidated':
        continue
    last=events[-1] if events else None
    if last is not None and not r['ok'] and not last['ok'] and last['status']==r['status']:
        last['consecutive']+=1
        continue
    if last:
        end=trace[i]
        last['next_decision_pose']=end['odom_xyyaw']
        last['elapsed_sim_s']=round((r['version']-last['version'])*.1,2)
        last['observed_area_change_m2']=round(r['measured_m2']-last['measured_m2'],5)
        if last['planned_end']:
            last['at_position_before_new_decision']=dist(end['odom_xyyaw'][:2],last['planned_end'][:2])<1.e-6
    summary={k:r.get(k) for k in ('version','measured_pose','status','ok','prefix_source','intermediate_target','planned_end',
        'remaining_goal_m','terminal_reason','why','passage_sites','measured_m2','scored','executed_prior_cells',
        'executed_hard_cells','executed_unsupported_cells','detour_proof','changes','stats','word')}
    summary['prior_trial_outcomes']=Counter(v for x,v in r.get('prefix_trials',[]))
    summary['consecutive']=1
    events.append(summary)
print(json.dumps(dict(recorded_receipts=len(nav),steps=len(trace)-1,status=Counter(r['status'] for r in nav),
                      closest=min((r['remaining_goal_m'],r['version']) for r in nav),last_remaining_m=nav[-1]['remaining_goal_m'],
                      events=events),indent=2))
