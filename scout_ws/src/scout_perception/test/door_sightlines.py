"""Post-hoc 3-D line tests from measured end poses, distinct from rolling LiDAR returns."""
from argparse import ArgumentParser
from pathlib import Path
from zipfile import ZipFile
import json

import numpy as np
from scipy.ndimage import distance_transform_edt
from audit_door_local import FOLDERS
from audit_door_strip import load, masks, require, file_hash
from door_support_bound import SCENE, MESH_SHA, pinned

FLOOR = -.005843222
WINDOW = (32, 369)
CHECK = [(53,396),(56,396),(60,396),(63,395)]
FRAMES = {'sensor01':[719,721,776,783], 'probe01':[857,867,875,876,885,946],
          'detour02':[871,872,881]}


def contacts(mesh, ids, start, destinations):
    """First 3D segment hit before each endpoint. Broad phase contains the entire segment."""
    hits = []
    for end in destinations:
        direction = np.asarray(end)-start
        good = ((mesh.min(1) <= np.maximum(start,end)+1.e-8) &
                (mesh.max(1) >= np.minimum(start,end)-1.e-8)).all(1)
        a, b, c = mesh[good].transpose(1,0,2)
        edge, other = b-a, c-a
        h = np.cross(direction,other)
        det = (edge*h).sum(1)
        allowed = np.abs(det)>1.e-13
        denom = np.where(allowed,det,1.)
        s = start-a
        u = (s*h).sum(1)/denom
        q = np.cross(s,edge)
        v = (q*direction).sum(1)/denom
        t = (q*other).sum(1)/denom
        ok = allowed & (u >= -1.e-9) & (v >= -1.e-9) & (u+v <= 1.+1.e-9) & (t > 0) & (t < 1.-1.e-7)
        if ok.any():
            j = np.argmin(np.where(ok,t,np.inf))
            hits.append(dict(triangle=int(ids[good][j]), xyz=(start+t[j]*direction).tolist()))
        else:
            hits.append(None)
    return hits


def context(p, o, q):
    source, _ = masks(p)
    i, j = o-q
    require(min(i, j, 240-i, 240-j) >= 31, 'incomplete window')
    # Reorient to increasing world coordinates before comparing consecutive crops.
    local = source[i-31:i+32,j-31:j+32][::-1,::-1]
    require(local.any(), 'no nearest')
    far = distance_transform_edt(~local)[6:-6,6:-6]*.04 > .25
    return local, far


def delta(before, after, q):
    prev, old = before
    curr, new = after
    added = np.argwhere(curr & ~prev)+q-31
    regained = np.argwhere(old & ~new)+q-25
    affected = []
    for g in regained:
        sources = added[np.sum((added-g)**2,axis=1) <= 39]
        require(len(sources)>0, 'missing cause of new near cell')
        affected.append(dict(cell=g.tolist(), new_sources=sources.tolist()))
    return dict(q=list(q), far_before=int(old.sum()),far_after=int(new.sum()),added=added.tolist(),
                removed=(np.argwhere(prev & ~curr)+q-31).tolist(),near_gained=affected,
                near_lost=(np.argwhere(new & ~old)+q-25).tolist())


def audit():
    scene = np.frombuffer(pinned(SCENE,MESH_SHA),dtype='<f8').reshape(-1,3,3)
    lo, hi = scene.min(1), scene.max(1)
    ids = np.flatnonzero(((lo <= [4.5,17.2,4.]) & (hi >= [-.1,12.8,-.15])).all(1))
    mesh = scene[ids]
    target = [[x*.04,y*.04,FLOOR] for x,y in CHECK]
    target += [[2.2,15.79743,FLOOR+.5], [.4479685,14.4,FLOOR+.5],
               [2.12,15.24,FLOOR+1.], [2.12,15.24,FLOOR]]
    def columns(x0,x1,y0,y1):
        hit = (lo[:,0]<=x1)&(hi[:,0]>=x0)&(lo[:,1]<=y1)&(hi[:,1]>=y0)
        return np.flatnonzero(hit).tolist()
    candidate_volumes = dict(west=columns(-.02,.62,13.14,15.66),
                             east=columns(1.74,2.50,14.82,15.66))
    records, changes = [], []
    for run, frames in FRAMES.items():
        d = FOLDERS[run]
        m = json.loads((d/'rejection_cdr.json').read_text())
        require(file_hash(d/'rejection_cdr.zip')==m['sha256'],'archive mismatch')
        trajectory = list(map(json.loads,(d/'trajectory.jsonl').read_text().splitlines()))
        previous = {}
        with ZipFile(d/'rejection_cdr.zip') as z:
            for n in frames:
                p,o,pose = load(z,m,n)
                require(np.allclose(pose,trajectory[n-1]['odom_xyyaw'],atol=1.e-8,rtol=0) and
                        abs(trajectory[n-1]['z']-FLOOR)<1.e-8,'registered pose')
                x,y,yaw = pose
                start = np.array((x+.1725*np.cos(yaw),y+.1725*np.sin(yaw),FLOOR+.84849))
                require(((np.asarray([start,*target]) >= [-.1,12.8,-.15]) &
                         (np.asarray([start,*target]) <= [4.5,17.2,4.])).all(),'broad phase')
                obs = []
                for q in CHECK:
                    i,j = o-q
                    h = p['h'][i,j]
                    obs.append(dict(q=q, h=float(h) if np.isfinite(h) else None,
                                    me=bool(p['me'][i,j]),fresh=bool(p['fresh'][i,j]),ob=bool(p['ob'][i,j])))
                detail = []
                for q,k in [((31,360),6),((32,365),6),(WINDOW,2),((33,369),2)]:
                    local, far = context(p,o,q)
                    i,j = o-q
                    s = p['s'][k,i,j]
                    detail.append(dict(q=q, k=k, far=int(far.sum()), s=float(s) if np.isfinite(s) else None))
                    if run=='sensor01' and n>=721 and q==(31,360):
                        cells = np.argwhere(far)+q-25
                        require(len(cells)==267 and set(map(tuple,cells))==(
                            {(u,v) for u in range(6,10) for v in range(335,386)} |
                            {(u,v) for u in range(50,57) for v in range(377,386)}), 'different gaps')
                    if n in (876,872) and q in (WINDOW,(32,365)):
                        changes.append(dict(run=run,n=n,**delta(previous[q],(local,far),q)))
                    previous[q] = local, far
                records.append(dict(run=run,n=n,pose=pose,axis=start.tolist(),current=obs,readers=detail,
                                    occluders=contacts(mesh,ids,start,target)))
    return dict(mesh_sha256=MESH_SHA, candidate_xy_overlaps=candidate_volumes, target_xyz=target,
                records=records, transitions=changes)


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args = parser.parse_args()
    result = audit()
    with args.output.open('x') as out:
        json.dump(result,out,allow_nan=False,indent=2)
    for row in result['records']:
        print(row['run'],row['n'],['clear' if a is None else a['triangle'] for a in row['occluders']])
    for item in result['transitions']:
        print(item['run'], item['n'],item['q'],item['far_before'],item['far_after'],item['near_gained'])
