"""Read-only bounds for explicitly rejected cells from audit_real_ingress.py.

The geometric interval test over-approximates all possible visibility events.
It does not integrate a grid, fit a surface or substitute for a GPU replay.
"""
from collections import Counter
from hashlib import sha256
import json

import numpy as np
from audit_real_ingress import OUT, raw_positions, scans, require, time_ns, EPS


def possible_visibility(world,eye,cell,height):
    # Enclose each segment eligible for visibility: t in [0, min(2, d-sqrt(.1))].
    # The continuous interval contains all discrete GPU samples. Conservatively
    # discard only intervals that cannot cross the expanded XY box or whose
    # minimum height is too high to decrement the measured elevation.
    v=world-eye
    length=np.linalg.norm(v,axis=1)
    good=length>.316
    v=v[good]
    length=length[good]
    lo=np.zeros_like(length)
    hi=np.minimum(2.0001/length,1.-.316/length)
    for k in (0,1):
        diff=cell[k]*.04-eye[k]
        axis=v[:,k]
        tiny=np.abs(axis)<1.e-10
        denom=np.where(tiny,1.,axis)
        a=(diff-.0201)/denom
        b=(diff+.0201)/denom
        lo=np.maximum(lo,np.where(tiny,0.,np.minimum(a,b)))
        hi=np.minimum(hi,np.where(tiny,1.,np.maximum(a,b)))
        hi[tiny & (abs(diff)>.0201)]=-1.
    valid=hi>=lo
    low=eye[2]+np.minimum(v[:,2]*lo,v[:,2]*hi)
    # Original criterion is h > z_ray + .01 - .05*min(variance,1).
    return int(np.count_nonzero(valid & (low<=height+.0401)))


def audit():
    source=OUT/'real_ingress_audit.json'
    first={}
    for row in json.loads(source.read_text())['rows']:
        for item in row['quality_cells']:
            first.setdefault(tuple(item['cell']),row['frame'])
        for attempt in row.get('candidates',[]):
            if attempt['result'][0]=='obstacle':
                first.setdefault(tuple(attempt['result'][1]),row['frame'])
    records={q:dict(cell=q,first_in_disputed_sweep=n,returns=[],possible_visibility=[])
             for q,n in first.items()}
    for n,msg in enumerate(scans(),1):
        if n>max(first.values()):
            break
        with np.load(OUT/'registered'/f'frame_{n:04}.npz') as file:
            p={k:file[k] for k in ('ns','xy','h','base','lidar','me','fresh','ob','hard')}
        require(int(p['ns'])==time_ns(msg),'same-stamp raw endpoints required')
        sensor,local,hits,cells,gap,filtered=raw_positions(msg,p)
        origin=120+np.rint(p['xy'][:2]/.04).astype(int)
        eye=p['lidar'][:3,3]
        active=~filtered
        direct=hits[active]
        for q,data in records.items():
            if n>first[q] or 'first_quality' in data:
                continue
            i,j=origin-q
            if not (0<=i<241 and 0<=j<241):
                continue
            h=float(p['h'][i,j])
            a=active & (np.abs(hits[:,:2]-.04*np.asarray(q))<=.02+EPS).all(axis=1)
            if p['fresh'][i,j]:
                require(a.any(),'no candidate at fresh observation')
                data.update(last_fresh=n,h=h,returns=[],possible_visibility=[],
                            noise_upper=float(.05*np.max(sensor[a,2]**2)))
                continue
            if 'last_fresh' not in data:
                continue
            require(np.isfinite(h) and abs(data['h']-h)<.00005,'unmodelled height change')
            if a.any():
                dz=hits[a,2]-eye[2]
                # These observed endpoints lie strictly below the optical origin
                # and pass the minimum distance and ramp checks independently of XY.
                require(np.max(dz)<0. and np.min(np.linalg.norm(sensor[a],axis=1))>.3001 and
                        np.min(gap[a])>EPS and a.sum()<100 and p['me'][i,j] and
                        not p['hard'][i,j],'ambiguous candidate set or accepted endpoint')
                delta=hits[a,2]-h
                data['returns'].append(dict(frame=n,count=int(a.sum()),
                    min_world_z=float(hits[a,2].min()),max_world_z=float(hits[a,2].max()),
                    min_delta_from_fused=float(delta.min()),max_delta_from_fused=float(delta.max()),
                    minimum_bin_margin_m=float(gap[a].min()),local_xyz_min=local[a].min(0).tolist(),
                    local_xyz_max=local[a].max(0).tolist()))
            age=n-data['last_fresh']
            if age>=5:
                visibility=possible_visibility(direct,eye,q,h)
                if visibility:
                    data['possible_visibility'].append([n,visibility])
            if p['ob'][i,j]:
                require(not p['hard'][i,j],'expected quality veto only')
                patch=np.s_[i-1:i+2,j-1:j+2]
                neighbour=p['h'][patch][p['me'][patch]]
                require((np.abs(neighbour-h)<.12).any(),'isolated-point rejection not ruled out')
                bound=data['noise_upper']+.01*age
                count=sum(v['count'] for v in data['returns'])
                only_time=not count and not data['possible_visibility']
                group=('time_only' if only_time else
                       'extra_increment_required' if bound<.25-1.e-5 else 'indeterminate')
                data.update(first_quality=n,ticks=age,variance_upper_time_only=bound,
                            rejected_returns=count,outlier_variance_increment=count*.01,
                            variance_upper_including_outliers=bound+count*.01,group=group)
    require(all('first_quality' in d for d in records.values()),'incomplete diagnostic records')
    return dict(scope='Post hoc bounds only. A nonempty possible_visibility set is not an observed ray update. Source masks and matched raw returns are never changed.',
                source_sha256=sha256(source.read_bytes()).hexdigest(),
                counts=dict(Counter(d['group'] for d in records.values())),records=list(records.values()))


if __name__=='__main__':
    print(json.dumps(audit(),indent=2,allow_nan=False))
