#!/usr/bin/env python3
"""Native Garage, offline only. Audit world XYZ/RPY at 1 ms, including sample zero.

This module never consumes a route, score, simulation API or control stream. Geometry
is a diagnostic against the original DAE surface, not a contact-dynamics solution.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[name] = '1'
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from audit_pose import GARAGE, GARAGE_HASH, load_mesh, rotation
from qualify import coverage
from audit_beams import TABLE

WORLD = TABLE.with_name('scout.world')
WORLD_HASH = 'a2950f27b54755ecee9522dfdb5df1dc5ebba223a692f1b8c758a73e4514eab9'
R, U, EPS, LIMIT = .16459, .11653 / 2., 1.e-8, .020
WHEEL = ((.249,.29153), (.249,-.29153), (-.249,.29153), (-.249,-.29153))
NAMES = ('front_left', 'front_right', 'rear_left', 'rear_right')
BOXES = ((.4625,.19,.12979,.33979), (.465,.350,.005,1.), (.485,.370,.005,1.))
KEYS = ('base','body','pad') + tuple('wheel_'+s for s in NAMES) + tuple('contact_'+s for s in NAMES)
# Norm bounds from origin to the farthest point, for Euler interpolation.
RAD = [math.sqrt(x*x+y*y+z*z) for x,y,_,z in BOXES] + [
    math.sqrt((.249+R)**2+(.29153+U)**2+(2*R)**2)] * 8
TICK = 1_000_000


def need(flag, reason):
    if not flag:
        raise ValueError(reason)


def check_model():
    raw = WORLD.read_bytes()
    need(sha256(raw).hexdigest() == WORLD_HASH, 'unexpected original Scout world')
    features = ET.fromstring(raw).findall('.//model[@name="scout_lab"]/link/collision')
    need(len(features) == 5, 'expected original collision set')
    positions = set()
    for obj in features:
        x,y,z,r,p,h = [float(t) for t in obj.findtext('pose').split()]
        if obj.find('geometry/box') is not None:
            need([x,y,z,r,p,h] == [0,0,.23479,0,0,0] and
                 list(map(float,obj.findtext('geometry/box/size').split())) == [.925,.38,.21], 'box')
        else:
            need(abs(abs(r)-math.pi/2)<1e-10 and p==h==0 and abs(z-R)<1e-14 and
                 float(obj.findtext('geometry/cylinder/radius'))==R and
                 float(obj.findtext('geometry/cylinder/length'))==2*U, 'wheel')
            positions.add((x,y))
    need(positions==set(WHEEL), 'wheel centres')


def clip(poly, axis, lower, upper):
    """Closed polygon clipped by an axis slab, retaining point and line tangencies."""
    for sign,v in ((1,lower),(-1,upper)):
        if not poly:
            break
        a=poly[-1]
        prev=sign*(a[axis]-v)
        out=[]
        for b in poly:
            curr=sign*(b[axis]-v)
            if (prev>=0)!=(curr>=0):
                u=prev/(prev-curr)
                out.append(tuple(a[k]+u*(b[k]-a[k]) for k in (0,1,2)))
            if curr>=0:
                out.append(b)
            a,prev=b,curr
        poly=out
    return poly


def cylinder(poly, x, y, low, high, pad):
    """Exact finite cylinder intersection after width and height clipping.

    The projected xz polygon is convex. Its distance to the axle is zero if the
    axle lies inside. Otherwise the nearest point is on a projected edge.
    """
    q=clip(poly,1,y-U-pad,y+U+pad)
    if q:
        q=clip(q,2,low-pad,high+pad)
    if not q:
        return False
    rr=(R+pad)**2
    prev=q[-1][0]-x
    z=q[-1][2]-R
    pos=neg=False
    for b in q:
        u,v=b[0]-x,b[2]-R
        dx,dz=u-prev,v-z
        cross=prev*v-z*u
        pos |= cross>0
        neg |= cross<0
        den=dx*dx+dz*dz
        f=max(0.,min(1.,-(prev*dx+z*dz)/den)) if den else 0.
        if (prev+f*dx)**2+(z+f*dz)**2<=rr:
            return True
        prev,z=u,v
    # Collinear polygons can have all cross products zero, yet lie away
    # from the axle. Their distance was already tested above.
    return bool(pos != neg)


def overlap(slot, tri, delta):
    if slot<3:
        a,w,lo,hi=BOXES[slot]
        p=clip(tri,0,-a-delta,a+delta)
        if p:
            p=clip(p,1,-w-delta,w+delta)
        return bool(p and min(t[2] for t in p)<=hi+delta and max(t[2] for t in p)>=lo-delta)
    x,y=WHEEL[(slot-3)%4]
    return cylinder(tri,x,y,*( (.005,2*R) if slot<7 else (0.,.005) ),delta)


def section(tri, x):
    """Intersect a triangle with local X=x. Sort shared edges identically."""
    points=[]
    for j,b in enumerate(tri):
        a=tri[j-1]
        if b[0]==x:
            points.append((b[1],b[2]))
        if min(a[0],b[0]) < x < max(a[0],b[0]):
            p,q=(a,b) if a[0]<b[0] else (b,a)
            u=(x-p[0])/(q[0]-p[0])
            points.append((p[1]+u*(q[1]-p[1]),p[2]+u*(q[2]-p[2])))
    return (min(points),max(points)) if points else None


def restrict(seg, lower, upper):
    (p,h),(q,k)=seg
    a,b=max(p,lower),min(q,upper)
    if a>b:
        return None
    if p==q:
        return a,b,min(h,k),max(h,k)
    l=h+(k-h)*((a-p)/(q-p))
    r=h+(k-h)*((b-p)/(q-p))
    return a,b,min(l,r),max(l,r)


def check_width(segments, y):
    """Classify a complete body-normal tread line, including both tyre edges.

    Only certify when the union of in-tolerance segments covers a slightly
    wider line. A partially out-of-band segment is not evidence of coverage.
    """
    l,h=y-U,y+U
    good=[]; high=[]; ambiguous=False; values=[]; seen=[]
    for face,seg in segments:
        part=restrict(seg,l-EPS,h+EPS)
        if part is None:
            continue
        a,b,low,top=part
        if low>.2+EPS or top<-.2-EPS:
            continue
        seen.append(face)
        exact=restrict(seg,l,h)
        if exact:
            values.extend(exact[2:])
        if low>=-LIMIT+EPS and top<=LIMIT-EPS:
            good.append((a,b))
        elif exact and exact[3]>LIMIT+EPS and exact[2]<.2-EPS:
            high.append(face)
        elif top>=-LIMIT-EPS:
            ambiguous=True
    cursor=l-EPS
    gap=0.
    for a,b in sorted(good):
        gap=max(gap,a-cursor)
        cursor=max(cursor,b)
    gap=max(gap,h+EPS-cursor)
    if high:
        status='upper_surface_out_of_band'
    elif ambiguous:
        status='uncertain_height'
    elif gap==0.:
        status='covered'
    elif gap<=4*EPS:
        status='uncertain_edge'
    else:
        status='missing_or_low'
    return status,seen,values


class Runs:
    """Run-length encoding with DAE IDs. End indices are inclusive."""
    def __init__(self):
        self.rows=[]
        self.count=Counter()
        self.first={}
        self.faces=set()

    def add(self, index, state, faces):
        ids=sorted(set(faces))
        self.faces.update(ids)
        self.count[state]+=1
        if state not in self.first:
            self.first[state]=[index,ids]
        if self.rows and self.rows[-1][1]+1==index and self.rows[-1][2]==state and self.rows[-1][3]==ids:
            self.rows[-1][1]=index
        else:
            self.rows.append([index,index,state,ids])

    def result(self):
        return dict(counts=dict(self.count),first=self.first,face_ids=sorted(self.faces),spans=self.rows)


def candidates(mesh, lo, hi, centre, extent):
    return np.flatnonzero(((lo<=centre+extent)&(hi>=centre-extent)).all(1))


def vertical_certificate(mesh, ids, n, tread, ang, wheel, first, last):
    """Prove vertical support over *all* interpolated tyre-width positions.

    Bounding endpoint chords by |q|*(sum |delta Euler|)^2/8 encloses the
    entire Rz Ry Rx interpolation. The z range applies to every point of
    the closed XY rectangle. Only unmodified, eligible original triangles
    contribute to its projected union. Other faces in the upper probe band
    force subdivision or an unresolved result, never a pass.
    """
    u=tread[first:last+1,wheel]
    err=EPS+.431*float(ang[first:last].max(initial=0.))**2/8.
    lo=u.min(axis=(0,1))-err
    hi=u.max(axis=(0,1))+err
    good=[]; uncertain=[]; limit=0.
    for j,tri in enumerate(mesh):
        p=clip(tri,0,lo[0],hi[0])
        if p:
            p=clip(p,1,lo[1],hi[1])
        if not p:
            continue
        low=min(q[2] for q in p); top=max(q[2] for q in p)
        if low>hi[2]+.20+EPS or top<lo[2]-LIMIT-EPS:
            continue
        height=max(hi[2]-low,top-lo[2])
        if n[j]>.7 and height<LIMIT-EPS:
            good.append(j)
            limit=max(limit,height)
        else:
            uncertain.append(j)
    used=[ids[j] for j in good+uncertain]
    if not good or uncertain:
        return False,used,None
    ok,gap=coverage([mesh[j] for j in good],lo,hi)
    return bool(ok and gap==0.),used,limit


def refine(shape, tri, p, delta, speed_bound, first, budget=128, max_depth=10):
    """Subdivide an ambiguous 1 ms bound, never assign a hit to an outer bound.

    Each shrunken hit retains one fixed point of an original triangle throughout
    the segment. An expanded miss proves separation over that segment. Separate
    observed boundary hits from witnesses on the interpolant.
    """
    count=0
    def visit(a,b,depth):
        nonlocal count
        if count>=budget:
            return 'unresolved'
        count+=1
        mid=(a+b)*.5
        pose=p+delta*mid
        local=((tri-pose[:3])@rotation(pose)).tolist()
        pad=(b-a)*.5*speed_bound+EPS
        if not overlap(shape,local,pad):
            return 'clear'
        if overlap(shape,local,-pad):
            return 'persistent_hit'
        if depth>=max_depth:
            return 'interpolated_hit' if overlap(shape,local,-EPS) else 'unresolved'
        left=visit(a,mid,depth+1)
        right=visit(mid,b,depth+1)
        if left==right:
            return left
        if 'persistent_hit' in (left,right) or 'interpolated_hit' in (left,right):
            return 'interpolated_hit'
        return 'unresolved'

    result=visit(0.,1.,0)
    end=p+delta
    last=overlap(shape,((tri-end[:3])@rotation(end)).tolist(),-EPS)
    if result=='persistent_hit':
        need(first and last,'inconsistent sustained intersection')
    elif first or last:
        need(result!='clear','interval excludes an observed endpoint')
        return 'hit_at_start' if first else 'hit_at_end'
    return result


def audit(poses, stamps):
    """Return JSON-compatible per-shape and per-wheel audit, with no online dependencies."""
    check_model()
    p=np.asarray(poses,dtype=np.float64)
    ts=np.asarray(stamps)
    need(p.ndim==2 and p.shape[1]==6 and len(p)>0 and np.isfinite(p).all(), 'invalid XYZ/RPY')
    need(ts.shape==(len(p),) and ts.dtype.kind in 'iu' and
         np.array_equal(ts,np.arange(len(p),dtype=np.int64)*TICK), 'missing or duplicate 1 ms tick')
    need(np.max(abs(p[:,3:5]))<math.pi/2, 'outside tread orientation domain')
    mesh=load_mesh(GARAGE)
    lo,hi=mesh.min(1),mesh.max(1)
    # Nominal poses are observed. Only segments between them use interpolation.
    d=np.diff(p,axis=0)
    d[:,5]=np.arctan2(np.sin(d[:,5]),np.cos(d[:,5]))
    angular=np.abs(d[:,3:]).sum(axis=1)
    travel=np.linalg.norm(d[:,:3],axis=1)
    need((travel<.005).all() and (angular<.025).all(),'discontinuous 1 ms readback')
    rot=np.array([rotation(row) for row in p])
    q=np.array([[[x,y-U,0.],[x,y+U,0.]] for x,y in WHEEL])
    tread=p[:,None,None,:3]+np.einsum('nij,abj->nabi',rot,q)
    need(np.linalg.norm(q,axis=2).max()<.431,'tread curvature bound')
    sample=[Runs() for _ in KEYS]
    segments=[Runs() for _ in KEYS[:7]]
    line=[Runs() for _ in WHEEL]
    low=[None]*4; high=[None]*4
    bound=[Runs() for _ in WHEEL]
    vertical_max=[None]*4
    peaks=[None,None,None]
    max_motion_guard=0.
    refine_checks=0
    for block in range(0,len(p),100):
        end=min(len(p),block+100)
        # Include the endpoint at the next block. A sphere over all padded
        # shapes (1.18 m) plus the local ray and maximum admitted 1 ms drift.
        mid=p[block,:3]
        ext=1.45+abs(p[block:min(end+1,len(p)),:3]-mid).max(axis=0)
        near=candidates(mesh,lo,hi,mid,ext)
        part=mesh[near]; ids=near.tolist()
        normal=np.cross(part[:,1]-part[:,0],part[:,2]-part[:,0])
        normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1.e-30)
        polys=part.tolist()

        def certify(i,j,w):
            ok,faces,height=vertical_certificate(polys,ids,normal[:,2],tread,angular,w,i,j)
            if not ok and j-i>1:
                middle=(i+j)//2
                certify(i,middle,w);certify(middle,j,w)
                return
            if ok:
                vertical_max[w]=max(vertical_max[w] or 0.,height)
            for k in range(i,j):
                bound[w].add(k,'covered' if ok else 'unresolved',faces)

        for w in range(4):
            for a in range(block,min(len(p)-1,end),25):
                certify(a,min(a+25,end,len(p)-1),w)
        for i in range(block,end):
            # In current body coordinates, translation plus angular arc
            # bounds the displacement of any point of the given solid.
            moving=i<len(p)-1
            pads=[EPS+float(travel[i])+radius*float(angular[i]) if moving else EPS for radius in RAD]
            max_motion_guard=max(max_motion_guard,max(pads))
            observed=[[] for _ in KEYS]; close=[[] for _ in KEYS]
            possible=[[] for _ in KEYS[:7]]; persistent=[[] for _ in KEYS[:7]]
            local=((part-p[i,:3])@rot[i]).tolist()
            local_up=(normal@rot[i,:,2]).tolist()
            profile={.249:[],-.249:[]}
            def item(slot, tri, face):
                # An exact witnessed intersection is retained even if the
                # swept envelope is numerically more conservative.
                clearance=pads[slot] if slot<7 else EPS
                if not overlap(slot,tri,clearance):
                    return
                if slot<7:
                    possible[slot].append(face)
                if overlap(slot,tri,-EPS):
                    observed[slot].append(face)
                    if slot<7 and overlap(slot,tri,-clearance):
                        persistent[slot].append(face)
                    if slot<3:
                        a,w,z0,z1=BOXES[slot]
                        cut=clip(clip(tri,0,-a,a),1,-w,w)
                        top=min(z1,max(t[2] for t in cut))-z0
                        if peaks[slot] is None or top>peaks[slot][0]:
                            peaks[slot]=[top,i,face]
                elif overlap(slot,tri,EPS):
                    close[slot].append(face)

            for j,tri in enumerate(local):
                x1,x2,x3=tri[0][0],tri[1][0],tri[2][0]
                y1,y2,y3=tri[0][1],tri[1][1],tri[2][1]
                z1,z2,z3=tri[0][2],tri[1][2],tri[2][2]
                xl,xh=min(x1,x2,x3),max(x1,x2,x3)
                yl,yh=min(y1,y2,y3),max(y1,y2,y3)
                zl,zh=min(z1,z2,z3),max(z1,z2,z3)
                pad=pads[2]
                if xl>.485+pad or xh<-.485-pad or yl>.37+pad or yh<-.37-pad or zl>1.+pad or zh<-.2-pad:
                    continue
                face=ids[j]
                if zl<=.2+EPS and zh>=-.2-EPS and local_up[j]>0.:
                    for ax in profile:
                        if xl<=ax<=xh:
                            seg=section(tri,ax)
                            if seg:
                                profile[ax].append((face,seg))
                if zh>=.005-pad:
                    for s,(a,w,b,t) in enumerate(BOXES):
                        if zh>=b-pad and zl<=t+pad and xl<=a+pad and xh>=-a-pad and yl<=w+pad and yh>=-w-pad:
                            item(s,tri,face)
                if zl>2*R+pad or zh<-pad:
                    continue
                for w,(u,v) in enumerate(WHEEL):
                    if xh<u-R-pad or xl>u+R+pad or yh<v-U-pad or yl>v+U+pad:
                        continue
                    if zh>=.005-pad:
                        item(w+3,tri,face)
                    if zh>=-EPS and zl<=.005+EPS:
                        item(w+7,tri,face)

            for w,(x,y) in enumerate(WHEEL):
                state,faces,heights=check_width(profile[x],y)
                line[w].add(i,state,faces)
                if heights:
                    low[w]=min(min(heights),low[w] if low[w] is not None else math.inf)
                    high[w]=max(max(heights),high[w] if high[w] is not None else -math.inf)
            for s in range(len(KEYS)):
                status='hit' if observed[s] else 'touch_or_near' if close[s] else 'clear'
                sample[s].add(i,status,observed[s] or close[s])
                if moving and s<7:
                    if persistent[s]:
                        segments[s].add(i,'persistent_hit',persistent[s])
                    elif possible[s]:
                        tests={}
                        for face in possible[s]:
                            refine_checks+=1
                            vote=refine(s,mesh[face],p[i],d[i],pads[s]-EPS,face in observed[s])
                            tests.setdefault(vote,[]).append(face)
                        for outcome in ('persistent_hit','hit_at_start','hit_at_end',
                                        'interpolated_hit','unresolved','clear'):
                            if outcome in tests:
                                segments[s].add(i,outcome,[] if outcome=='clear' else tests[outcome])
                                break
                    else:
                        segments[s].add(i,'clear',[])
    obj={}
    for s,name in enumerate(KEYS):
        obj[name]=dict(poses=sample[s].result())
        if s<7:
            obj[name]['intervals']=segments[s].result()
        if s<3:
            obj[name]['highest_overlap_above_lower_face_m__index__face']=peaks[s]
    wheels={}
    for i,name in enumerate(NAMES):
        wheels[name]=dict(body_normal_full_width=line[i].result(),world_vertical_interval=bound[i].result(),
                          normal_dz_extrema_m=[low[i],high[i]],vertical_certified_bound_m=vertical_max[i])
    def proven(indices):
        return bool(len(d) and all(sample[i].count['clear']==len(p) and
                                   segments[i].count['clear']==len(d) for i in indices))
    certified=bool(len(d) and all(w.count['covered']==len(p) for w in line) and
                   all(w.count['covered']==len(d) for w in bound))
    return dict(poses=len(p),intervals=len(d),first_ns=int(ts[0]),last_ns=int(ts[-1]),
                input_world_xyz_rpy_sha256=sha256(p.astype('<f8').tobytes()).hexdigest(),
                mesh_sha256=GARAGE_HASH,world_sha256=WORLD_HASH,source_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                thresholds_m=dict(uncertainty=EPS,tyre_width=2*U,tyre_radius=R,
                                  ground_tolerance=LIMIT,obstacle_band_from=.005,reference_top=1.),
                unflagged=dict(actual_five=proven([0,3,4,5,6]),body=proven([1]),pad=proven([2]),support=certified),
                shapes=obj,support=wheels,maximum_interval_padding_m=max_motion_guard,
                adaptive_face_tests=refine_checks,
                convention='Indices are milliseconds from zero. Runs [first,last,state,faces] include last index. '
                'Interval i spans [i,i+1]. Face IDs are original zero-based DAE triangle IDs. '
                'A shape hit is a strict intersection. Touch or near stays undecided. Contact slots are '
                '0–5 mm diagnostic samples only. Persistent hit uses erosion by the arc and translation bound. '
                'Endpoint and interpolated hits certify existence only. Unresolved intervals remain unqualified. '
                'Full-width support along body Z is checked at every supplied pose. Continuous world-vertical '
                'coverage is certified over chord-enclosing patches. World XYZ and shortest yaw, roll and pitch '
                'interpolate linearly between recorded samples. No unobserved motion or contact dynamics are proved.')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('npz',type=Path,help='poses[N,6] world XYZ/RPY and stamps[N] in nanoseconds from zero')
    args=ap.parse_args()
    with np.load(args.npz,allow_pickle=False) as data:
        result=audit(data['poses'],data['stamps'])
    print(json.dumps(result,allow_nan=False,sort_keys=True,separators=(',',':')))
