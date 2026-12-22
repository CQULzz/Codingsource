"""After shutdown only. Bound the finite-aperture intersection over every executed tick."""
from argparse import ArgumentParser
from pathlib import Path
from hashlib import sha256
import json
from math import cos,sin,hypot,remainder,tau,ceil
import numpy as np
from overlap import clip,section,area
from preflight import analyse

def polygon(x,y,yaw,a,b):
    c,s=cos(yaw),sin(yaw)
    return [(x+c*u-s*v,y+s*u+c*v) for u,v in ((a,b),(-a,b),(-a,-b),(a,-b))]


def band(poly,xs,ys):
    window=clip(clip(poly,1,ys[0],1),1,ys[1],-1)
    local=clip(clip(window,0,xs[0],1),0,xs[1],-1)
    if not local:
        return None
    return (min(min(q[0]-xs[0],xs[1]-q[0]) for q in window),max(q[1] for q in local)-ys[0])


def center_segment_hits(p,q,xs,ys):
    lo,hi=0.,1.
    for k,limits in (('x',xs),('y',ys)):
        d=q[k]-p[k]
        if abs(d)<1.e-12:
            if not limits[0]<=p[k]<=limits[1]:
                return False
        else:
            a,b=sorted((v-p[k])/d for v in limits)
            lo=max(a,lo);hi=min(b,hi)
    return lo<=hi


def evaluate(rows,dims,xs,ys):
    a,b=dims['length_m']/2,dims['width_m']/2
    radius=hypot(a,b)
    active=[]
    sampled=[]
    enclosed=[]
    for i,(p,q) in enumerate(zip(rows,rows[1:]),1):
        dx,dy,turn=q['x']-p['x'],q['y']-p['y'],remainder(q['yaw']-p['yaw'],tau)
        if (max(p['y'],q['y'])+radius<ys[0] or min(p['y'],q['y'])-radius>ys[1] or
                max(p['x'],q['x'])+radius<xs[0] or min(p['x'],q['x'])-radius>xs[1]):
            continue
        # Each subinterval lies in the mid-pose rectangle enlarged by the
        # maximum corner chord plus a half-translation on the two body axes.
        n=max(1,ceil(abs(turn)*radius/.0001))
        found=False
        for j in range(n):
            u=(j+.5)/n
            x,y,t=p['x']+u*dx,p['y']+u*dy,p['yaw']+u*turn
            extra=2*radius*sin(abs(turn)/(4*n))+1.e-12
            aa=a+extra+abs(cos(t)*dx+sin(t)*dy)/(2*n)
            bb=b+extra+abs(-sin(t)*dx+cos(t)*dy)/(2*n)
            out=band(polygon(x,y,t,aa,bb),xs,ys)
            if out is None:
                continue
            found=True
            enclosed.append(out)
            mid=band(polygon(x,y,t,a,b),xs,ys)
            if mid is not None:
                sampled.append(mid)
        for r in (p,q):
            v=band(polygon(r['x'],r['y'],r['yaw'],a,b),xs,ys)
            if v is not None:
                sampled.append(v)
        if found:
            active.append(i)
    if not active:
        return dict(tick_intervals=[])
    return dict(tick_intervals=active,minimum_lateral_clearance_interval_m=[min(z[0] for z in enclosed),min(z[0] for z in sampled)],
                greatest_depth_interval_m=[max(z[1] for z in sampled),max(z[1] for z in enclosed)],
                confirmed_from_approach_and_back=(rows[active[0]-1]['y']<ys[0] and rows[active[-1]]['y']<ys[0]),
                enclosure_pieces_with_overlap=len(enclosed))


if __name__=='__main__':
    args=ArgumentParser()
    args.add_argument('folder',type=Path)
    args.add_argument('mesh',type=Path)
    cfg=args.parse_args()
    raw=(cfg.folder/'trajectory.jsonl').read_bytes()
    rows=[json.loads(line) for line in raw.splitlines()]
    sweep=json.loads((cfg.folder/'sweep.json').read_text())
    mesh=cfg.mesh.read_bytes()
    actual=sha256(mesh).hexdigest()
    fixture=json.loads(Path(__file__).with_name('geometry.json').read_text())
    assert actual==sweep['mesh_sha256']==fixture['mesh_sha256']
    assert sha256(raw).hexdigest()==sweep['trajectory_sha256']
    assert all(r['stamp_ns']==k*100000000 for k,r in enumerate(rows,1))
    scene=analyse(np.frombuffer(mesh,dtype='<f8').reshape(-1,3,3))
    opening=scene['opening']
    assert opening==fixture['opening']
    xs,ys=opening['x_m'],opening['y_m']
    centers=[i for i,(p,q) in enumerate(zip(rows,rows[1:]),1) if center_segment_hits(p,q,xs,ys)]
    detail={k:evaluate(rows,d,xs,ys) for k,d in scene['envelopes'].items()}
    print(json.dumps(dict(mesh_sha256=actual,trajectory_sha256=sweep['trajectory_sha256'],opening=opening,
          centre_inside_segment_starts=centers,envelopes=detail,complete_crossing_excluded_by_centre=not centers,
          scope='Original scene cross-section. Straight or pivot interpolation between consecutive actual 100 ms readbacks. Lateral clearance applies within the finite opening, not to every scene surface.'),
          allow_nan=False,indent=2))
