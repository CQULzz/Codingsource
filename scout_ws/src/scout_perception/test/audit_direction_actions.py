"""Compare recorded HT lookups before motion. No inference, replanning, or model intervention."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from math import isfinite, hypot, atan2
from pathlib import Path
from zipfile import ZipFile

from grid_map_msgs.msg import GridMap
import numpy as np
from rclpy.serialization import deserialize_message
from scout_navigation import lattice as T
from scout_navigation.motion import centre, yawbin
from scout_navigation.messages import decode_grid
from audit_door_context import TICK, file_hash, masks, require
from audit_sweeps import motion, PRIOR


def pack(values):
    if not values:
        return None
    return dict(count=len(values),p0_25_50_75_100=np.percentile(values,[0,25,50,75,100]).tolist())


def lookup(p,a,key):
    x,y,k,z=key
    i,j=a-[x,y]
    require(0<=i<=240 and 0<=j<=240,'reader outside local crop')
    score=float(p['s'][k,i,j])
    if isfinite(score):
        return dict(key=key,state='pass' if score>=z/100 else 'low',score=score,margin=score-z/100)
    reason='obstacle' if p['ob'][i,j] else 'unknown' if not p['me'][i,j] else 'context'
    return dict(key=key,state='missing',reason=reason,
                both_in_prior=(x,y) in PRIOR and centre(key) in PRIOR)


def summarize(rows):
    values=[v for row in rows for v in row['reads']]
    out=dict(actions=len(rows),gate_visits=len(values),distance_m=sum(abs(t['signed_m']) for t in rows),
             yaw_change_rad=sum(abs(t['turn_rad']) for t in rows),
             all_body_measured=sum(t['all_measured'] for t in rows),
             body_entirely_outside_prior=sum(t['outside_prior'] for t in rows))
    for which in ('body','travel','same_pixel_opposite'):
        reads=[v[which] for v in values if which in v]
        if not reads:
            continue
        groups=[[v[which] for v in r['reads']] for r in rows if r['reads'] and which in r['reads'][0]]
        out[which]=dict(counts=dict(Counter(v['state'] for v in reads)),
                        min_margin_per_complete_action=pack([min(v['margin'] for v in row) for row in groups
                                                        if all('margin' in v for v in row)]),
                        scored_margin=pack([v['margin'] for v in reads if 'margin' in v]),
                        missing_reasons=dict(Counter(v['reason'] for v in reads if 'reason' in v)),
                        missing_both_prior=sum(v.get('both_in_prior',False) for v in reads),
                        actions_with_missing=sum(any(v['state']=='missing' for v in row) for row in groups),
                        actions_with_low=sum(any(v['state']=='low' for v in row) for row in groups))
        if which=='body':
            continue
        pairs=[(v['body'],v[which]) for v in values if which in v]
        out[which]['body_vs_alternative']=dict(Counter(f"{b['state']}/{t['state']}" for b,t in pairs))
        out[which]['finite_conflict_actions']=[r['frame'] for r in rows if any(
            v['body']['state']!=v[which]['state'] and 'score' in v['body'] and 'score' in v[which]
            for v in r['reads'])]
    return out


def audit(folder):
    history=json.loads((folder/'history.json').read_text())
    for name in ('trajectory.jsonl','rejection_cdr.json','rejection_cdr.zip','receipts.jsonl'):
        require(file_hash(folder/name)==history['sha256'][name],'archive changed')
    manifest=json.loads((folder/'rejection_cdr.json').read_text())
    trajectory=[json.loads(r) for r in (folder/'trajectory.jsonl').read_text().splitlines()]
    receipts=[json.loads(r)['result'] for r in (folder/'receipts.jsonl').read_text().splitlines()]
    require(len(trajectory)==len(receipts)+1==manifest['count']+1,'archive length')
    records=[]
    stationary=0
    with ZipFile(folder/'rejection_cdr.zip') as archive:
        for n,(t,u,r) in enumerate(zip(trajectory[:-1],trajectory[1:],receipts,strict=True),1):
            ns=n*TICK
            require(ns==t['stamp_ns']==r['stamp_ns']==u['source_plan_ns']==u['nav_ack_ns'] and
                    u['stamp_ns']==ns+TICK and r==u['source_status'] and r['version']==n,'control receipt')
            entry=manifest['frames'][str(ns)]['/scout/ht']
            blob=archive.read(entry['name'])
            require(sha256(blob).hexdigest()==entry['sha256'],'grid CDR')
            d,w=u['signed_m'],u['turn_rad']
            if not d and not w:
                stationary+=1
                continue
            require(r['ok'] and r['path_poses']>0,'motion without path')
            kind='F' if d>0 else 'R' if d<0 else 'turn'
            grid=deserialize_message(blob,GridMap)
            p=decode_grid(grid)
            masks(p)
            require(grid.header.frame_id=='map' and p['ns']==ns,'grid header')
            a=120+np.rint(np.array(p['xy'][:2])/.04).astype(int)
            body,keys=motion(t,u)
            i,j=(a-np.array(list(body))).T
            require(not np.any(p['ob'][i,j]),'veto in body')
            reads=[]
            for key in sorted(keys):
                x,y,k,z=key
                v=dict(body=lookup(p,a,key))
                if d:
                    k2=(k+(4 if d<0 else 0))%8
                    require(yawbin(atan2(u['y']-t['y'],u['x']-t['x']))==k2,'displacement yaw mismatch')
                    cx,cy=centre(key)
                    h,l=T.OFF[k2]
                    v['travel']=lookup(p,a,(cx+h,cy+l,k2,z))
                    if d<0:
                        v['same_pixel_opposite']=lookup(p,a,(x,y,k2,z))
                reads.append(v)
            records.append(dict(frame=n,ns=ns,ht_sha256=entry['sha256'],from_pose=t['odom_xyyaw'],
                signed_m=d,turn_rad=w,kind=kind,body_cells=len(body),all_measured=bool(p['me'][i,j].all()),
                outside_prior=not any(q in PRIOR for q in body),reads=reads))
    groups={k:[z for z in records if z['kind']==k] for k in ('F','R','turn')}
    return dict(run=folder.name,archive_sha256=manifest['sha256'],paired_frames=manifest['count'],
             stationary=stationary,scope='Same-stamp map BEFORE each executed increment. A missing score stays '
             'missing, including inside the prior. No reconstruction of navigation latches or simulated alternatives. '
             'Turn has no translation bearing. Travel changes channel and anchor on reverse, same_pixel_opposite '
             'changes channel alone. Repeated gate visits are not independent tests.',
             groups={k:summarize(rows) for k,rows in groups.items()},
             fully_measured_outside_prior={k:summarize([z for z in rows if z['all_measured'] and z['outside_prior']])
                                            for k,rows in groups.items()},rows=records)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    print(json.dumps(audit(parser.parse_args().directory),allow_nan=False,indent=2))
