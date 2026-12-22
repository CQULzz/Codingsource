"""Compare a real repeat up to the previously documented trustworthy prefix."""
from argparse import ArgumentParser
import json
from pathlib import Path

p=ArgumentParser()
p.add_argument('folder',type=Path)
args=p.parse_args()
here=Path(__file__).resolve().parent
original=here.parent/'indoor_door_detour01'
folder=args.folder
def lines(f):
    return list(map(json.loads,f.read_bytes().split(b'\n')[:-1]))
bound=json.loads((original/'archival_diagnosis.json').read_text())['continuous_confirmed_actions']
a=lines(original/'trajectory.jsonl')
path=folder/'trajectory.jsonl'
if not path.exists():
    path=Path('/tmp/scout77dev/trials')/folder.name/'feedback/trajectory.jsonl'
b=lines(path)
nav=[r['result'] for r in lines(original/'audit.jsonl') if r['topic']=='navigation_status']
old_sources=json.loads((original/'sources.json').read_text())
new_sources=json.loads((folder/'sources.json').read_text())
changed=[k for k in sorted(set(old_sources)|set(new_sources)) if old_sources.get(k)!=new_sources.get(k)]
n=min(bound,len(b)-1)
assert n>0
report={}
for i in range(n+1):
    for k in ('stamp_ns','x','y','z','yaw','odom_xyyaw','signed_m','turn_rad','source_version','nav_ack_ns','source_plan_ns','cloud_sha256'):
        if a[i][k]!=b[i][k]:
            report.setdefault(k,i+1)
    if i:
        row=b[i]['source_status']
        for k in ('status','word','ok','measured_pose','intermediate_target','prefix_source','why','prefix_trials','detour_proof','measured_cells'):
            if row.get(k)!=nav[i-1].get(k):
                report.setdefault('plan.'+k,i)
if (folder/'rejection_cdr.json').is_file():
    src=json.loads((original/'rejection_cdr.json').read_text())['frames']
    trial=json.loads((folder/'rejection_cdr.json').read_text())['frames']
    for i in range(1,n+2):
        key=str(i*100000000)
        for k in ('/scout/ht','/scout/odom'):
            if trial.get(key,{}).get(k,{}).get('sha256')!=src[key][k]['sha256']:
                report.setdefault(k+'.raw_cdr',i)
print(json.dumps(dict(reference=original.name,paired_actions=n,readbacks=n+1,previous_confirmed_actions=bound,
    first_differences=report,changed_sources=changed,compared_raw_packets=(folder/'rejection_cdr.json').is_file(),
    latest_entity_pose=b[-1]['odom_xyyaw'],latest_entity_stamp_ns=b[-1]['stamp_ns']),indent=2))
