"""Inspect already committed executor records. No DDS or direct interaction with the simulator."""
from pathlib import Path
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
import math

p=ArgumentParser()
p.add_argument('trial',type=Path)
args=p.parse_args()
folder=args.trial
trace=next((path for path in (folder/'trajectory.jsonl',folder/'feedback/trajectory.jsonl',
    Path('/tmp/scout77dev/trials')/folder.name/'feedback/trajectory.jsonl') if path.is_file()),None)
if trace is None:
    raise SystemExit('No entity feedback yet')
rows=list(map(json.loads,trace.read_bytes().split(b'\n')[:-1]))
bad=[]
changes=[]
versions=[]
for i,(prev,row) in enumerate(zip(rows,rows[1:]),1):
    r=row.get('source_status')
    n=i*100_000_000
    valid=bool(r and n==r['stamp_ns']==r['map_ns']==r['plan_ns']==prev['stamp_ns']==row['nav_ack_ns']
        and r['version']==i==row['source_version'] and row['stamp_ns']==n+100_000_000
        and math.dist(prev['odom_xyyaw'][:2],r['measured_pose'][:2])<1.e-7
        and abs(math.remainder(prev['yaw']-r['measured_pose'][2],math.tau))<1.e-7
        and ((not row['signed_m'] and not row['turn_rad']) or (r['ok'] and row['source_plan_ns']==n)))
    if not valid:
        bad.append(i)
        continue
    if r['status']!='revalidated':
        changes.append((i,r['status'],r.get('prefix_source'),r.get('intermediate_target') or r.get('target')))
    versions.append(r)
if versions:
    last=versions[-1]
    print(dict(entities=len(rows),continuous=(bad[0]-1 if bad else len(versions)),gaps=bad[:8],
        latest_pose=rows[-1]['odom_xyyaw'],sim_stamp_seconds=rows[-1]['stamp_ns']/1.e9,
        measured_m2=last['measured_m2'],remaining_goal_m=last.get('remaining_goal_m'),at_final_goal=last.get('at_final_goal'),
        max_hard=max(r['executed_hard_cells'] for r in versions),max_unsupported=max(r['executed_unsupported_cells'] for r in versions),
        status=Counter(r['status'] for r in versions),last_decisions=changes[-4:]))
else:
    print(dict(entities=len(rows),gaps=bad))
