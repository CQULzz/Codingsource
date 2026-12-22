"""Forensic checks on a sealed replay. Never modify observations or planner decisions."""
from argparse import ArgumentParser
from collections import Counter, defaultdict
from pathlib import Path
from math import dist
import json
import numpy as np

from archive_second import read_frame, digest, require, N
from audit_archive_history import GOAL, DIAMETER, Evidence, raw_ranges
from scout_navigation.messages import decode_grid


def cluster(rows):
    return dict(timestamps=len(rows),multi_cell_timestamps=sum(v>1 for v in rows.values()),
        cell_events=sum(rows.values()),maximum=max(rows.values()),mean=float(np.mean(list(rows.values()))))


def sensitivities(folder,history_file):
    ledger=list(map(json.loads,(folder/'frames.jsonl').read_text().splitlines()))
    history=json.loads(history_file.read_text())
    require(len(ledger)==N and history['index_sha256']==digest(folder/'frames.jsonl'),'different source')
    cases=history['first_contacts']
    begin,end=defaultdict(list),defaultdict(list)
    for event in cases:
        begin[event['anchor_frame']].append(event)
        end[event['first_overlap']].append(event)
    require(len({tuple(e['q']) for e in cases})==len(cases),'episodes overlap, change the cohort key')
    anchors=Counter()
    positives=Counter()
    joints=Counter()
    critical=Counter()
    pair_only=Counter()
    active={}
    outcomes=Counter()
    details=[]
    target=[]
    conditions=Counter()
    for n,record in enumerate(ledger,1):
        messages=read_frame(folder,record)
        p=decode_grid(messages['ht'])
        o=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
        file=folder/'detail'/f'{n:04}.npz'
        require(digest(file)==record['sha256']['detail'],'detail mismatch')
        with np.load(file,allow_pickle=False) as data:
            limits=raw_ranges(data)
            sensor=data['lidar'][:2,3].tolist()
            lo,hi,_=limits
            i,j=o-GOAL
            if 0<=i<241 and 0<=j<241:
                bins=data['bins']
                same=(bins[:,2]==1)&(bins[:,0]==(266-i)*293+266-j)
                z=float(p['h'][i,j])
                delta=abs(p['h'][i-1:i+2,j-1:j+2]-z)
                mask=p['me'][i-1:i+2,j-1:j+2].copy()
                mask[1,1]=False
                target.append(dict(frame=n,ns=record['ns'],ij=[int(i),int(j)],h=z,
                    measured=bool(p['me'][i,j]),fresh=bool(p['fresh'][i,j]),ob=bool(p['ob'][i,j]),
                    hard=bool(p['hard'][i,j]),direct_near_neighbors=int((mask&(delta<.12)).sum()),
                    measured_neighbors=int(mask.sum()),max_abs_neighbor_delta_m=float(delta[mask].max()) if mask.any() else None,
                    native_z_m=data['world'][same,2].tolist(),
                    variance=float(data['variance'][i+25,j+25]) if 'variance' in data else None))
        for q,r in active.items():
            i,j=o-q
            if min(i,j)<0 or max(i,j)>=241:
                continue
            require(not p['hard'][i,j],'more recent hard invalidates the anchor')
            previous=len(r.records)
            r.update(n,o,sensor,p,limits)
            if len(r.records)==previous:
                continue
            a,b=i+25,j+25
            hood=lo[a-2:a+3,b-2:b+3].copy()
            hood[2,2]=np.inf
            hood[2+q[0]-r.pair[0],2+q[1]-r.pair[1]]=np.inf
            highest=float(hi[a,b])
            other=bool(highest-hood.min()>.18)
            r.records[-1]['other_step']=other
            joints[n]+=1
            if other:
                conditions['paired_views_with_alt_step']+=1
        for event in end[n]:
            q=tuple(event['q'])
            r=active.pop(q)
            require(len(r.records)==event['records'] and abs(r.span-event['baseline_m'])<1.e-9 and
                r.confirmed==event['repeated'] and r.mixed==event['mixed'],'different joint evidence')
            i,j=o-q
            axes=dict(measured=bool(p['me'][i,j]),quality=bool(p['ob'][i,j] and not p['hard'][i,j]),
                all_eight_scores=bool(np.isfinite(p['s'][:,i,j]).all()),fresh=bool(p['fresh'][i,j]))
            for k,v in axes.items():
                if v:
                    conditions[k]+=1
            anchors[r.n]+=1
            votes=[(a['n'],b['n']) for u,a in enumerate(r.records) for b in r.records[u+1:]
                if dist(a['sensor'],b['sensor'])>=DIAMETER]
            valid=bool(votes and not (r.mixed or r.confirmed))
            require(valid==(event['why']=='separated'),'different diameter stratum')
            others=[e['n'] for e in r.records if e['other_step']]
            if others:
                conditions['episodes_with_alt_step']+=1
            decisive=set()
            if valid:
                positives[r.n]+=1
                decisive=set.intersection(*(set(edge) for edge in votes))
                critical.update(decisive)
                pair_only.update({t for pair in votes for t in pair})
                outcomes['diameter']+=1
                outcomes['with_alt_step']+=bool(others)
                outcomes['survives_any_one_joint_omission']+=not decisive
                outcomes['known_eight_scores']+=axes['all_eight_scores']
                outcomes['joint_clean_window']+=any(dist(a['sensor'],b['sensor'])>=DIAMETER
                    for u,a in enumerate(r.records) if a['clean'] and a['window']
                    for b in r.records[u+1:] if b['clean'] and b['window'])
            details.append(dict(cell=q,anchor=r.n,first_contact=n,eligible=valid,joint=[e['n'] for e in r.records],
                other_possible_step=others,critical_joint=sorted(decisive),**axes))
        for event in begin[n]:
            q=tuple(event['q'])
            i,j=o-q
            require(p['hard'][i,j] and q not in active,'wrong original hard')
            active[q]=Evidence(n,q,tuple(event['low']),event['anchor_difference_m'])
    require(not active and sum(anchors.values())==len(cases),'unfinished episodes')
    success=sum(positives.values())
    loo_anchor=[dict(t=t,omitted=v,num=success-positives[t],den=len(cases)-v,
        ratio=(success-positives[t])/(len(cases)-v)) for t,v in sorted(anchors.items())]
    loo_joint=[dict(t=t,joint_cell_count=v,critical=critical[t],remaining=success-critical[t])
               for t,v in sorted(joints.items())]
    g={r['frame']:r for r in target}
    require(list(g)==history['goal_cell']['visible_frames'] and not any(r['hard'] for r in target),'goal chronology')
    require(all(r['direct_near_neighbors']>0 for r in target if r['ob']),'cannot exclude isolated outlier')
    require(g[210]['fresh'] and g[232]['measured'] and g[233]['ob'] and
        all(not g[n]['native_z_m'] for n in range(211,247)),'goal return history changed')
    require(all(not v['hard'] and not v['direct'] and not v['in_window'] and v['veto']
        for v in history['goal_cell']['refusals']),'different goal obstacle')
    return dict(source=folder.name,index_sha256=history['index_sha256'],history_sha256=digest(history_file),
        scope='One first historical-only cell contact per original world cell. Neighbor check uses raw in-map '
            'endpoints within the original 5x5 at each joint timestamp excluding the selected pair, not surface truth. '
            'Anchor omission removes the original cohort. Joint omission removes corroboration only and never '
            'reverses a conflict or removes a hard flag. Neither changes the planner. No independent-episode inference.',
        cases=len(cases),anchors=cluster(anchors),joints=cluster(joints),diameter_joints=cluster(pair_only),
        observations=dict(conditions),separated=dict(outcomes),
        fraction=success/len(cases),anchor_timestamp_mean=float(np.mean([positives[t]/v for t,v in anchors.items()])),
        anchor_omission_ratio_range=[min(r['ratio'] for r in loo_anchor),max(r['ratio'] for r in loo_anchor)],
        joint_omission_count_range=[min(r['remaining'] for r in loo_joint),max(r['remaining'] for r in loo_joint)],
        goal=dict(cell=GOAL,refusal_count=len(history['goal_cell']['refusals']),last_fresh=210,
            last_measured=232,nonhard_rejection=233,last_in_crop=246,elapsed_sensor_s=(g[233]['ns']-g[210]['ns'])/1.e9,
            no_native_hits_after_210_through_246=True,isolated_outlier_excluded_by_near_neighbor=True,
            variance_at_233_recorded=g[233]['variance'] is not None,
            qualification='Quality rejects a finite height without the isolated outlier pattern. The variance '
                'test failed. Exact variance and possible visibility cleanup contributions are unrecorded.',
            rows=target),
        omitted_anchor=loo_anchor,omitted_joint=loo_joint,episodes=details)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('history_file',type=Path)
    a=parser.parse_args()
    print(json.dumps(sensitivities(a.folder,a.history_file),allow_nan=False,separators=(',',':')))
