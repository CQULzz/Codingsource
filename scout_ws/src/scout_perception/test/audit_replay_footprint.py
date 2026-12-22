"""Bound where recorded static vetoes intersect the yaw-only archived Scout model.

No inference, new observation, obstacle release or simulated/physical command.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from math import cos, sin
from pathlib import Path
import json
import numpy as np

from scout_navigation import lattice as T
from scout_navigation.motion import geometry
from audit_replay_timeline import require
from audit_replay_withdrawal import read,packet


def zones(pose,rig):
    x,y,a,g=pose
    body=geometry((0.,0.),pose,(0.,0.))[0]
    def rect(u,v,l,w):
        cx=x+u*cos(a)-v*sin(a)
        cy=y+u*sin(a)+v*cos(a)
        i,j=round(cx/T.S),round(cy/T.S)
        return {(i+dx,j+dy) for dx,dy in T._rect(cx-i*T.S,cy-j*T.S,a,l,w)}
    patch=set()
    shadow=set()
    for wheel in (r for name,r in rig.items() if 'wheel' in name):
        u,v=wheel['pose'][:2]
        require(abs(wheel['base_z'])<1.e-8,'unexpected wheel plane')
        patch.update(rect(u,v,0.,wheel['width']/2))
        shadow.update(rect(u,v,wheel['radius'],wheel['width']/2))
    base=rig['collision_base_link_0']
    under=rect(*base['pose'][:2],base['size'][0]/2,base['size'][1]/2)
    require(patch<=shadow<=body and under<=body,'model alignment')
    z=dict(tangent=patch,wheel_shadow=shadow-patch,under_chassis=under-shadow,other=body-shadow-under)
    require(sum(map(len,z.values()))==len(body),'geometry partition')
    return z


def region(q,z):
    out,=[k for k,a in z.items() if q in a]
    return out


def exact_prefix(folder,obs,plans,rig):
    prefix,*rows=map(json.loads,(folder/'capture.jsonl').read_text().splitlines())
    hard=set()
    visits=Counter()
    by_frame=[]
    veto=set()
    seen=set()
    require(prefix['frames']==len(rows)==64,'prefix')
    for n,r in enumerate(rows,1):
        full=obs[n-1]
        f=folder/'registered'/f'frame_{n:04}.npz'
        require(r['grid_sha256']==full['sha256'] and r['ns']==full['ns'] and
            r['npz_sha256']==sha256(f.read_bytes()).hexdigest(),'not the same observed prefix')
        with np.load(f) as a:
            origin=120+np.rint(a['xy'][:2]/.04).astype(int)
            me,ob,h,fresh=(a[k] for k in ('me','ob','hard','fresh'))
        hard.update(map(tuple,(origin-np.argwhere(h)).tolist()))
        z=zones(tuple(plans[n-1]['measured_pose']),rig)
        stats=Counter()
        # The veto state outside this specific footprint also enters later footprints.
        veto.difference_update(map(tuple,(origin-np.argwhere(fresh)).tolist()))
        veto.update(map(tuple,(origin-np.argwhere(ob)).tolist()))
        veto.update(hard)
        seen.update(map(tuple,(origin-np.argwhere(me)).tolist()))
        for name,cells in z.items():
            for q in cells:
                ij=tuple(origin-q)
                if me[ij] and q not in veto:
                    continue
                c=('current_hard' if h[ij] else 'quality' if ob[ij] else
                   'historical_hard' if q in hard else 'latched_quality' if q in veto else
                   'lost' if q in seen else 'never')
                stats[c]+=1
                visits[c,name]+=1
        require(stats==Counter(full['failure_categories']),'wrong prefix reconstruction')
        by_frame.append(dict(frame=n,missing=dict(stats)))
    return hard,{k:{name:v for (category,name),v in visits.items() if category==k}
                 for k in sorted({label for label,name in visits})}


def audit(folder,prefix,model):
    main,obs,plans=read(folder)
    rig=json.loads(model.read_text())['collisions']
    require(len(rig)==5,'archived body and four wheels required')
    seed,prefix_visits=exact_prefix(prefix,obs,plans,rig)
    topics=[r for r in main if r['topic']=='ht']
    require(len(topics)==len(obs) and all('expired' not in r['layers'] for r in topics),'wire profile')
    frames=[]
    primary={}
    static=[]
    for r,s in zip(obs,plans,strict=True):
        zones_at_pose=zones(tuple(s['measured_pose']),rig)
        body=set().union(*zones_at_pose.values())
        require(len(body)==r['body'],'body mismatch')
        z=r['failure_categories']
        why=r['why']
        m=r['missing']
        first=None
        if m:
            require(why[0] in ('obstacle','unknown') and r['state']=='unsafe_ingress','unexpected body veto')
            first=tuple(why[1])
            label='+'.join(sorted(z))
            primary.setdefault(label,Counter())[region(first,zones_at_pose)]+=1
            static.append(r['frame'])
        frames.append((r,zones_at_pose,body,first))
    # Backward pass for forensic bounds only. A *permanent* veto cannot have
    # existed earlier if a later measured body containing it was fully supported,
    # had no veto, or identified a lexicographically later first veto.
    impossible=set()
    candidates={}
    for r,z,body,first in reversed(frames):
        if set(r['failure_categories'])=={'historical_hard'}:
            candidates[r['frame']]=body-impossible
        if first is None or r['why'][0]=='unknown':
            impossible.update(body)
        else:
            impossible.update(q for q in body if q<first)
    known=set(seed)
    bounds=[]
    for r,z,body,first in frames:
        n=r['frame']
        if n<=64:
            continue
        if r['snapshot']:
            p=packet(folder,r)
            origin=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
            known.update(map(tuple,(origin-np.argwhere(p['hard'])).tolist()))
        if first is None or r['why'][0]=='unknown':
            require(not known&body,'contradiction with known permanent veto')
        else:
            require(not any(q<first for q in known&body),'bad first veto')
        if n not in candidates:
            continue
        known.add(first)
        must=known&body
        can={q for q in candidates[n] if q>=first}
        count=r['missing']
        require(must<=can and len(must)<=count<=len(can),'inconsistent bounds')
        if len(can)==count:
            known.update(can)
            must=can
        if len(must)==count:
            can=must
        groups=dict(z,all_wheels=z['tangent']|z['wheel_shadow'])
        limits={}
        for k,area in groups.items():
            lo=max(len(must&area),count-len(can-area))
            hi=min(len(can&area),count-len(must-area))
            require(0<=lo<=hi<=count,'bound')
            limits[k]=[lo,hi]
        bounds.append(dict(frame=n,missing=count,first=first,first_zone=region(first,z),
            known=len(must),candidate=len(can),limits=limits))
    summaries={}
    for k in bounds[0]['limits']:
        marks=[r['limits'][k] for r in bounds]
        summaries[k]=dict(visits_lower=sum(a for a,b in marks),visits_upper=sum(b for a,b in marks),
            frames_lower=sum(a>0 for a,b in marks),frames_upper=sum(b>0 for a,b in marks),
            frames_excluded=sum(b==0 for a,b in marks))
    require(len(bounds)==sum(set(r['failure_categories'])=={'historical_hard'} for r in obs),
            'exclusive historical vetoes also in prefix')
    return dict(run=folder.name,model_sha256=sha256(model.read_bytes()).hexdigest(),prefix=prefix.name,
        scope='Closed 4 cm world cells intersect the yaw-only archived simulation collision model. '
          'Tangent is the zero-deformation bottom generator of a cylinder. Wheel shadow excludes that line. '
          'Chassis is the projected box without those wheels. Other includes gaps and navigation padding. '
          'These are not physical tire loads or ground clearance. Later exclusions are forensic only. '
          'First veto is lexicographically selected, not a representative random sample. '
          'Cross-zone bounds are marginal, not jointly attainable. No expired layer was published.',
        sensor_frames=len(obs),static_body_gap_frames=len(static),
        counts_by_first_veto={k:dict(v) for k,v in primary.items()},
        prefix_visits_all_cells=prefix_visits,
        history_only=dict(frames=len(bounds),visits=sum(r['missing'] for r in bounds),
            exactly_localized_frames=sum(r['known']==r['missing'] for r in bounds),
            certain_visits=sum(r['known'] for r in bounds),by_region=summaries,rows=bounds))


if __name__=='__main__':
    a=ArgumentParser(description=__doc__)
    a.add_argument('folder',type=Path)
    a.add_argument('prefix',type=Path)
    a.add_argument('--model',type=Path,default=Path('evidence/perception/rig_geometry.json'))
    args=a.parse_args()
    print(json.dumps(audit(args.folder,args.prefix,args.model),indent=2,allow_nan=False))
