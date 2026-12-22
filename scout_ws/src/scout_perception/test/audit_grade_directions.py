"""Fixed-map audit of opposite *forward* transits over the same 4 cm segment.

Only observed and scored input is eligible. No commands are issued. A local
directional gate is neither an end-to-end route nor physical ground truth.
"""
from argparse import ArgumentParser
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import minimum_filter, distance_transform_edt

from scout_navigation.engine import quantize
from scout_navigation.terrain import Mission
from scout_navigation.motion import template, measured_sweep
from scout_navigation import lattice as T


def audit(directory, frame):
    previous=None
    mission=None
    driven=set()
    history=[]
    for n in range(1,frame+1):
        with np.load(directory/f'frame_{n:04}.npz') as f:
            p={k:f[k] for k in f.files}
        if int(p['ns'])!=n*100000000:
            raise ValueError('Expected complete 100 ms prefix')
        pose=tuple(p['root_m'])
        root=(*quantize(pose),0)
        if mission is None:
            mission=Mission('grade_audit',root,sim_prior=True,start_xy=(0.,0.))
        mission.ingest_ht(p,task=mission.task,parent=mission.version,root=root,readbacks=())
        driven.update(measured_sweep(previous,pose))
        observed=p['me'] & p['v'] & ~p['ob']
        covered=minimum_filter(p['me'].astype('u1'),size=(19,26),mode='constant',cval=0).astype(bool)
        distance=distance_transform_edt(np.pad(p['me'],1))[1:-1,1:-1]*T.S
        anchor=120+np.rint(p['xy'][:2]/T.S).astype(int)
        history.append((anchor,p['s'][[2,6]],observed,covered,distance))
        previous=pose
    # Physical motion is +y from (x,y) or -y from (x,y+1) in the 4 cm chart.
    down,dk,_=template(4,'F')
    up,uk,_=template(12,'F')
    footprint={(x,y) for x in range(-9,10) for y in range(-12,14)}
    if (T.S!=.04 or set(down)!=footprint or {(x,y+1) for x,y in up}!=footprint
            or set(dk)!={(0,12,2,50),(0,13,2,50)}
            or {(x,y+1,k,z) for x,y,k,z in uk}!={(0,-12,6,50),(0,-11,6,50)}):
        raise ValueError('Planner geometry or thresholds changed')
    origin,_,usable,complete,distance=history[-1]
    grade=usable & (p['slope_y']<=-np.tan(np.deg2rad(2)))
    same_cell=grade & ((p['s'][2]>=.50)!=(p['s'][6]>=.50))
    # Native arrays are indexed in -x,-y. The 26-column window at j
    # comprises j-13 through j+12 inclusive. Zero padding excludes boundaries.
    touched=np.zeros_like(usable)
    for x,y in driven:
        i,j=origin-[x,y]
        if 0<=i<241 and 0<=j<241:
            touched[i,j]=True
    undriven=minimum_filter((~touched).astype('u1'),size=(19,26),mode='constant',cval=0).astype(bool)
    valid=complete.copy()
    for offset in (12,13,-11,-12):
        valid &= np.roll(usable,offset,axis=1)
    # Name directions from the actual grade at the two centres, not the labels
    # for this scene. Exclude flat and discontinuous/uncertain centres.
    slope=p['plane_valid'] & (p['slope_y']<=-np.tan(np.deg2rad(2)))
    valid &= slope & np.roll(slope,1,axis=1)
    counts=Counter()
    counts['outside_prior_pairs']=0
    matrix=Counter()
    examples=[]
    def first_low(x,y,head):
        offsets=(12,13) if head==2 else (-12,-11)
        first=None
        seen=set()
        confirmed=set()
        for n,(anchor,scores,ok,covered,distances) in enumerate(history,1):
            i,j=anchor-[x,y]
            if not (0<=i<241 and 0<=j<241):
                continue
            for offset in offsets:
                q=j-offset
                if not (0<=q<241 and ok[i,q]):
                    continue
                score=float(scores[0 if head==2 else 1,i,q])
                if score<.50:
                    seen.add(n)
                    if covered[i,j]:
                        confirmed.add(n)
                    if first is None:
                        first=dict(frame=n,gate=[x,y+offset,head],score=score,
                                   measured_sweep=bool(covered[i,j]),
                                   distance_to_missing_m=float(distances[i,q]))
        if not seen:
            raise ValueError('latched gate has no low-score observation')
        return dict(**first,low_frames=sorted(seen),low_with_complete_sweep=sorted(confirmed))
    def label(d,u):
        return ('both' if u else 'downhill') if d else ('uphill' if u else 'neither')
    for i,j in zip(*np.where(valid)):
        x,y=map(int,origin-[i,j])
        # Same vehicle sweep, different fronts. Avoid comparing oppositely
        # oriented vehicles at the same *front* cell as identical transits.
        di=[j-12,j-13]
        ui=[j+11,j+12]
        score_down=float(np.min(p['s'][2,i,di]))
        score_up=float(np.min(p['s'][6,i,ui]))
        raw=label(score_down>=.50,score_up>=.50)
        dh=mission.layer.check((x,y,4,1),'F')[0]
        uh=mission.layer.check((x,y+1,12,1),'F')[0]
        historical=label(dh=='ok',uh=='ok')
        matrix[raw+' -> '+historical]+=1
        counts['eligible']+=1
        ahead=y*T.S>pose[1]+T.A
        behind=(y+1)*T.S<pose[1]-T.A
        outside=all((x+dx,y+dy) not in mission.prior for dx,dy in footprint)
        for category,enabled in [('all',True),('ahead',ahead),('behind',behind),('untraversed',undriven[i,j]),
                                 ('outside_prior',outside)]:
            if not enabled:
                continue
            counts[category+'_pairs']+=1
            counts[category+'_current_'+raw]+=1
            counts[category+'_mission_'+historical]+=1
        if raw in ('downhill','uphill') or historical in ('downhill','uphill'):
            low=[first_low(x,y,k) for k,status in ((2,dh),(6,uh)) if status=='latched_low']
            if raw=='both' and historical in ('downhill','uphill'):
                if len(low)!=1:
                    raise ValueError('asymmetry cannot be attributed to a unique low heading')
                counts['new_one_way_from_low']+=1
                counts['first_low_without_complete_sweep']+=int(not low[0]['measured_sweep'])
                counts['first_low_near_missing']+=int(low[0]['distance_to_missing_m']<=.080001)
                counts['never_low_with_complete_sweep']+=int(not low[0]['low_with_complete_sweep'])
            examples.append(dict(cell=[x,y],current=raw,mission=historical,
                downhill=score_down,uphill=score_up,downhill_status=dh,uphill_status=uh,
                first_low_by_locked_heading=low,
                untraversed=bool(undriven[i,j]),ahead=bool(ahead),outside_prior=outside,
                min_front_distance_to_missing_measurement_m=float(distance[i,di+ui].min())))
    return dict(frame=frame,ns=int(p['ns']),pose=pose,source=str(directory),
        scope='Same 4 cm horizontal segment in opposite forward headings. No pivot, reachability, dynamic response or safety test.',
        sweep_cells=len(footprint),same_front_grade_cells=int(grade.sum()),
        same_front_decision_differences=int(same_cell.sum()),
        same_front_differences_farther_than_8cm=int((same_cell&(distance>.080001)).sum()),
        counts=dict(sorted(counts.items())),current_to_mission=dict(sorted(matrix.items())),
        asymmetric_examples=examples)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--frame',type=int,default=18)
    args=parser.parse_args()
    if args.frame<=0:
        parser.error('positive frame index required')
    print(json.dumps(audit(args.directory,args.frame),indent=2,allow_nan=False))
