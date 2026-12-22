"""Identify contiguous observed records; never infer missing topic contents from Gazebo motion."""
from argparse import ArgumentParser
from collections import defaultdict
from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
import json
import re
from history import TICK, digest, stamp

p=ArgumentParser()
p.add_argument('folder',type=Path)
args=p.parse_args()
folder=args.folder
def load(name):
    return json.loads((folder/name).read_text())
q={x['stamp_ns']:x for x in map(json.loads,(folder/'trajectory.jsonl').open())}
logs=(folder/'launch.log').read_text()
rows={k:{} for k in ('ht','odom','navigation_status')}
for event in map(json.loads,(folder/'audit.jsonl').open()):
    k=event['topic']
    if k in rows:
        t=event.get('result',event)['stamp_ns']
        rows[k][t]=event
obs=load('rejection_cdr.json')
archive=folder/'rejection_cdr.zip'
assert digest(archive)==obs['sha256']
with ZipFile(archive) as z:
    for t,entry in obs['frames'].items():
        assert set(entry)=={'/scout/ht','/scout/odom'}
        for part in entry.values():
            raw=z.read(part['name'])
            assert stamp(raw)==int(t) and sha256(raw).hexdigest()==part['sha256']
records=sorted(q)
actual=set(records[:-1])
ids=[int(x) for x in re.findall(r'scout_planner\]: v(\d+) t=',logs)]
assert all(t==(i+1)*TICK for i,t in enumerate(records))
complete=0
for t in records[:-1]:
    if str(t) not in obs['frames'] or any(t not in r for r in rows.values()):
        break
    step=q[t+TICK]
    plan=rows['navigation_status'][t]['result']
    if (plan['version']!=step['source_version'] or t!=step['nav_ack_ns'] or t!=step['source_plan_ns']
            or (not plan['ok'] and (step['signed_m'] or step['turn_rad']))):
        break
    complete+=1
delays={}
for name,events in rows.items():
    times=sorted([(r['received_ns']-q[t]['wall_ns'],t) for t,r in events.items() if t in q])
    delays[name]=dict(maximum_s=times[-1][0]/1.e9,maximum_at=times[-1][1],median_s=times[len(times)//2][0]/1.e9)
old=folder.parent/'indoor_door_baseline01'
base=json.loads((old/'rejection_cdr.json').read_text())['frames']
other={r['result']['stamp_ns']:r['result'] for r in map(json.loads,(old/'audit.jsonl').open()) if r['topic']=='navigation_status'}
first={}
for r in map(json.loads,(old/'trajectory.jsonl').open()):
    t=r['stamp_ns']
    if str(t) not in base:
        continue
    for topic in ('/scout/ht','/scout/odom'):
        if base[str(t)][topic]['sha256']!=obs['frames'][str(t)][topic]['sha256']:
            first.setdefault(topic+'_cdr',t//TICK)
    for k in ('word','status','intermediate_target'):
        if other[t][k]!=rows['navigation_status'][t]['result'][k]:
            first.setdefault(k,t//TICK)
    for k in ('cloud_sha256','odom_xyyaw'):
        if r[k]!=q[t][k]:
            first.setdefault(k,t//TICK)
print(json.dumps(dict(boundary='Use only the consecutive, matched observed prefix for a closed-loop claim.',
      first_difference_from_baseline=first,continuous_confirmed_actions=complete,
      last_confirmed_action_ns=complete*TICK,resulting_pose=q[(complete+1)*TICK]['odom_xyyaw'],
      pairs_validated=len(obs['frames']),first_unmatched_pair_ns=(obs['count']+1)*TICK,
      controller_source_timestamp_mismatches=[t for t in records[1:] if not (q[t]['nav_ack_ns']==q[t]['source_plan_ns']==t-TICK
                               and q[t]['source_version']==t//TICK-1)],
      missing_from_audit_ns={k:sorted(actual-set(data)) for k,data in rows.items()},
      audit_delay_from_entity_wall=delays,raw_planner_log_pages=len(ids),planner_log_gaps=sorted(set(range(1,len(q)))-set(ids)),
      launch_log_rejections=logs.count('no_verified_prefix'),archive_lag_rule_frames=8,
      archive_bytes=obs['compressed_bytes'],reason=load('result.json')['reason'],
      last_entity=records[-1],last_entity_pose=q[records[-1]]['odom_xyyaw'],
      GPU_use_released=load('released.json')['GPU_use_released']),indent=2))
