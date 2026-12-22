"""Persistent visibility and endpoint repeatability around a recorded change of direction gates."""
from argparse import ArgumentParser
from collections import defaultdict
from hashlib import sha256
from itertools import islice
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
from audit_archive_context import REF,BAG,read,packet,ix,require,stats,raw_positions,EPS,time_ns,frames


def audit():
    records=json.loads((REF/'published_context.json').read_text())
    _,obs,plan=read(REF)
    before,after=[packet(REF,r) for r in obs[197:199]]
    raw=json.loads((REF/'independent.json').read_text())['source_sha256']
    windows=defaultdict(set)
    for r in records['rows']:
        x,y=r['gate'][:2]
        windows[r['state']].update((x+i,y+j) for i in range(-25,26) for j in range(-25,26))
    bounds=sorted(windows['fell_below'])
    keys=np.asarray(bounds)
    def select(p,k):
        a=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
        return p[k][tuple((a-keys).T)]
    a,b=select(before,'h'),select(after,'h')
    d=b-a
    ok=np.isfinite(d)
    fresh=select(after,'fresh')
    direct=select(after,'me')&select(before,'me')
    pairs=defaultdict(list)
    spans=[]
    for n,(scan,base,lidar,_,bracket) in enumerate(islice(frames(BAG),187,209),188):
        require(sha256(scan.data).hexdigest()==raw[str(n)] and
                time_ns(scan)==obs[n-1]['ns'] and np.allclose(obs[n-1]['base'],base,atol=1.e-9,rtol=0.),
                'moving sensor identity')
        _,local,hits,cells,gap,filtered=raw_positions(scan,dict(base=base,lidar=lidar))
        take=(gap>=EPS).all(axis=1)&~filtered
        take&=((cells>=keys.min(axis=0))&(cells<=keys.max(axis=0))).all(axis=1)
        members=defaultdict(list)
        for i in np.where(take)[0]:
            u=tuple(cells[i])
            if u in windows['fell_below']:
                members[u].append(i)
        for u,ixs in members.items():
            body=local[ixs].mean(axis=0)
            tilt=float((base[2,:3]-[0.,0.,1.])@body)
            z=float(hits[ixs,2].mean())
            require(abs(z-float(body[2])-base[2,3]-tilt)<1e-8,'height decomposition')
            pairs[u].append(dict(frame=n,n=len(ixs),z=z,base_z=float(base[2,3]),tilt_z=tilt,
                                 body_z=float(body[2]),spread=float(np.ptp(hits[ixs,2]))))
        spans.append(dict(frame=n,base_xyz=base[:3,3].tolist(),
            rpy_deg=Rotation.from_matrix(base[:3,:3]).as_euler('xyz',degrees=True).tolist(),
            bracket=bracket,covered=len(members)))
    deltas=defaultdict(list)
    both=[]
    h_before=[]
    h_after=[]
    nearest=[]
    selected=[]
    for k,q in enumerate(bounds):
        lines=pairs.get(q,[])
        t={r['frame']:r for r in lines}
        if 198 in t and 199 in t:
            both.append(k)
            for key in ('z','body_z','tilt_z','base_z'):
                deltas[key].append(t[199][key]-t[198][key])
        if 199 not in t or not ok[k]:
            continue
        h_before.append(t[199]['z']-a[k])
        h_after.append(t[199]['z']-b[k])
        early=[r for r in lines if r['frame']<199]
        late=[r for r in lines if r['frame']>199]
        if early and late:
            nearest.append(dict(cell=q,before=early[-1]['frame'],after=late[0]['frame'],
                  incoming_minus_prior=t[199]['z']-early[-1]['z'],incoming_minus_next=t[199]['z']-late[0]['z'],
                  next_minus_prior=late[0]['z']-early[-1]['z'],map_delta=float(d[k])))
        if q in {tuple(r['largest_at']) for r in records['rows'] if r['state']=='fell_below'}:
            selected.append(dict(cell=q,history=lines,before_height=float(a[k]),after_height=float(b[k])))
    require(len(selected)==2,'two recorded extrema required')
    groups={}
    for k,mask in [('all',ok),('fresh',fresh&ok),('not_fresh',~fresh&ok),
                   ('fresh_measured_both',fresh&direct&ok),('not_fresh_measured_both',~fresh&direct&ok)]:
        groups[k]=dict(delta=stats(d[mask]),over_1mm=int((abs(d[mask])>.001).sum()),
                       over_20mm=int((abs(d[mask])>.02).sum()),over_50mm=int((abs(d[mask])>.05).sum()))
    movement_summary={}
    for k in ('incoming_minus_prior','incoming_minus_next','next_minus_prior'):
        movement_summary[k]=stats([r[k] for r in nearest])
    return dict(reference=REF.name,scans=spans,distinct_window_cells=len(bounds),
        shared_with_retained_windows=len(windows['retained']&windows['fell_below']),
        published_heights=groups,immediate_raw_repeat=dict(cells=len(both),deltas={k:stats(v) for k,v in deltas.items()}),
        incoming_v199_minus_filter_before=stats(h_before),incoming_v199_minus_filter_after=stats(h_after),
        bracketing_raw_scans=movement_summary,extrema=selected,
        scope='Every unambiguous finite non-body endpoint is kept, before native internal filtering. '
          'World cells are fixed but endpoints need not be the same physical target. Later scans are only '
          'for retrospective repeatability. These data do not identify sensor error or prove traversability.')


if __name__=='__main__':
    print(json.dumps(audit(),indent=2,allow_nan=False))
