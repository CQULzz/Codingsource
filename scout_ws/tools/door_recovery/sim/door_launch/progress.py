"""Read local, complete audit lines. No ROS or simulator access."""
from pathlib import Path
from argparse import ArgumentParser
from math import dist
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from prior_audit import geometry
p=ArgumentParser()
p.add_argument('tag',nargs='?',default='indoor_door_detour01')
opts=p.parse_args()
folder=Path(__file__).resolve().parents[1]/opts.tag
nav=[r['result'] for r in map(json.loads,(folder/'audit.jsonl').read_bytes().split(b'\n')[:-1]) if r['topic']=='navigation_status']
if not nav:
    raise SystemExit('Waiting for first navigation status.')
last=nav[-1]
for q in [r for r in nav if r['status']!='revalidated'][-6:]:
    print(q['version'],q['status'],q['prefix_source'],q['intermediate_target'],q['why'])
full=[r for r in nav if geometry(*r['measured_pose'][:3])[1]>3.00000001]
print('Last',last['version'],last['status'],'pose',last['measured_pose'],'remaining',last['remaining_goal_m'],
      'min',min(r['remaining_goal_m'] for r in nav),'area',last['measured_m2'],
      'outside',len(full),'first_outside',full[0]['version'] if full else None,'max executed hard / unsupported',
      max(r['executed_hard_cells'] for r in nav),max(r['executed_unsupported_cells'] for r in nav),
      'MiB',round((folder/'rejection_cdr.zip').stat().st_size/2**20,2))
