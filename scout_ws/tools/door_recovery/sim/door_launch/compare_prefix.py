"""Compare independently generated paired CDR streams and measured controls."""
from argparse import ArgumentParser
from collections import Counter
import json
import math
from pathlib import Path

p=ArgumentParser()
p.add_argument('folder',type=Path)
p.add_argument('--base',type=Path,default=Path(__file__).resolve().parents[1]/'indoor_door_baseline01')
cfg=p.parse_args()
def read(root,key):
    return json.loads((root/key).read_text())

def streams(root):
    nav=[];mask=[];trace=[]
    for event in map(json.loads,(root/'audit.jsonl').open()):
        if event.get('topic')=='navigation_status':
            nav.append(event['result'])
        if event.get('topic')=='ht':
            mask.append({k:v for k,v in event.items() if k!='received_ns'})
    with (root/'trajectory.jsonl').open() as f:
        trace=list(map(json.loads,f))
    h=read(root,'history.json')
    if (root/'receipts.jsonl').is_file():
        actual={r['stamp_ns']:r for r in nav}
        for line in map(json.loads,(root/'receipts.jsonl').open()):
            r=line['result']
            if r['stamp_ns'] in actual:
                assert actual[r['stamp_ns']]==r
            actual[r['stamp_ns']]=r
        nav=[r for t,r in sorted(actual.items())]
    assert all(r['stamp_ns']==r['map_ns']==r['plan_ns']==r['version']*100000000 for r in nav)
    pairs=read(root,'rejection_cdr.json')['frames']
    return dict(nav=nav,mask=mask,trace=trace,pairs=pairs)

base,dst=cfg.base,cfg.folder
x,y=streams(base),streams(dst)
new,old=read(dst,'cmd.json'),read(base,'cmd.json')
assert [a for a in new[:-1] if not a.startswith('prefix_profile:=')]==old[:-1]
assert all(q['requested_goal']==x['nav'][0]['requested_goal'] and q['prefix_profile']=='detour'
           and q['search_profile']=='baseline' for q in y['nav'])
def signature(folder):
    raw=next(r for r in (folder/'launch.log').read_text().splitlines() if '"weight_sha256"' in r)
    return json.loads(raw[raw.index('{'):])
assert signature(base)==signature(dst)
diff={}
n=min(len(x['nav']),len(y['nav']))
for i in range(n):
    t=(i+1)*100000000
    if any(len(u['mask'])<=i or u['mask'][i]['stamp_ns']!=t or u['nav'][i]['stamp_ns']!=t
           or str(t) not in u['pairs'] for u in (x,y)):
        n=i
        break
    same={'ht_summary':x['mask'][i]==y['mask'][i]}
    for topic in ('/scout/ht','/scout/odom'):
        same[topic+'_cdr']=x['pairs'][str(t)][topic]['sha256']==y['pairs'][str(t)][topic]['sha256']
    for k in ['status','word','intermediate_target','ok','measured_cells','measured_pose','remaining_goal_m']:
        same[k]=x['nav'][i][k]==y['nav'][i][k]
    for k in ['cloud_sha256','odom_xyyaw','signed_m','turn_rad']:
        same[k]=x['trace'][i][k]==y['trace'][i][k]
    for k,v in same.items():
        if not v:diff.setdefault(k,i+1)
decisions=[]
first=False
for row in y['nav']:
    if row['status']=='revalidated':continue
    if not row['ok']:
        if first:continue
        first=True
    entry={k:row.get(k) for k in ['version','stamp_ns','measured_pose','status','ok','intermediate_target','prefix_source',
               'at_final_goal','remaining_goal_m','why','word','measured_m2','detour_proof','prefix_trials']}
    decisions.append(entry)
a=read(dst,'passage.json')
sig=read(dst,'sources.json')
was=read(base,'sources.json')
modules=[k for k in sorted(set(sig)|set(was)) if sig.get(k)!=was.get(k)]
q=y['nav']
stamps={r['stamp_ns'] for r in q if r['executed_support_cells']==r['executed_measured_cells'] and r['executed_support_cells']>0}
record=dict(reference=base.name,test=dst.name,same_goal_and_command_except_prefix_and_output=True,same_gpu_configuration=True,
        source_differences=modules,pages_compared=n,first_differences=diff,frames=len(y['trace']),reports=len(q),
        first_fully_measured_executed_sweep_ns=min(stamps,default=None),fully_measured_sweeps=len(stamps),
        rejected=Counter(r['status'] for r in q if not r['ok']),status=Counter(r['status'] for r in q),
        initial_remaining_m=q[0]['remaining_goal_m'],minimum_remaining_m=min(r['remaining_goal_m'] for r in q),
        last_remaining_m=q[-1]['remaining_goal_m'],last_audited_pose=q[-1]['measured_pose'],
        max_hard=max(r['executed_hard_cells'] for r in q),max_unsupported=max(r['executed_unsupported_cells'] for r in q),
        last_measured_m2=q[-1]['measured_m2'],arrival=a['arrival'],passage=a['passage'],sweep_ok=read(dst,'sweep.json')['ok'],decisions=decisions)
print(json.dumps(record,indent=2,allow_nan=False))
