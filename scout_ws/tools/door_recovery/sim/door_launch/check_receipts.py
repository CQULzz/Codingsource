"""Inspect only matched control observations, without substituting missing raw HT."""
from argparse import ArgumentParser
import json
import math
from pathlib import Path
from collections import Counter
from history import TICK

p=ArgumentParser()
p.add_argument('folder',type=Path)
cfg=p.parse_args()
folder=cfg.folder
trace=folder/'trajectory.jsonl'
if not trace.is_file():
    trace=Path('/tmp/scout77dev/trials')/folder.name/'feedback/trajectory.jsonl'
tr=[json.loads(b) for b in trace.read_bytes().split(b'\n')[:-1]]
logs=[json.loads(b) for b in (folder/'audit.jsonl').read_bytes().split(b'\n')[:-1]]
a={r['result']['stamp_ns']:r['result'] for r in logs if r['topic']=='navigation_status'}
try:
    pairs=json.loads((folder/'rejection_cdr.json').read_text())['frames']
except FileNotFoundError:
    pairs=None
assert tr[0]['stamp_ns']==TICK and tr[0].get('source_status') is None
gaps=[];conflicts=[];unaudited=[];missing=[];decisions=[]
prefix=0;raw_prefix=0
seen=Counter()
for i,(prev,q) in enumerate(zip(tr,tr[1:]),1):
    r=q.get('source_status')
    t=i*TICK
    match=bool(r and q['stamp_ns']==t+TICK and prev['stamp_ns']==t and
        q['nav_ack_ns']==r['map_ns']==r['stamp_ns']==r['plan_ns']==t and q['source_version']==r['version']==i and
        math.dist(r['measured_pose'][:2],prev['odom_xyyaw'][:2])<1.e-6 and
        abs(math.remainder(r['measured_pose'][2]-prev['yaw'],math.tau))<1.e-6 and
        (not (q['signed_m'] or q['turn_rad']) or (r['ok'] and r['word'] and q['source_plan_ns']==t)))
    if not match:
        gaps.append(i)
        continue
    seen[r['status']]+=1
    if t not in a:
        unaudited.append(i)
    elif a[t]!=r:
        conflicts.append(i)
    if pairs is not None and str(t) not in pairs:
        missing.append(i)
    if not gaps and not conflicts:
        prefix=i
        if not missing and pairs is not None:
            raw_prefix=i
    if r['status']!='revalidated':
        decisions.append({k:r.get(k) for k in ('version','status','measured_pose','intermediate_target','prefix_source','why','remaining_goal_m')})
print(json.dumps(dict(entities=len(tr),controller_prefix=prefix,raw_and_controller_prefix=raw_prefix if pairs is not None else None,
     missing_or_conflicting_permit=gaps,observer_missing=unaudited,observer_conflicting=conflicts,
     paired_archive_missing=missing if pairs is not None else None,status=seen,decisions=decisions,
     last_pose=tr[-1]['odom_xyyaw'],actual_sim_stamp_ns=tr[-1]['stamp_ns']),indent=2))
