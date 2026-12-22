"""Fixed-height horizontal Scout F primitives. No HT, planner or runtime dependencies."""
import os
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS','VECLIB_MAXIMUM_THREADS'):
    os.environ[k]='1'
import ctypes as ct
import xml.etree.ElementTree as ET
from math import hypot,sqrt,ceil,inf
from pathlib import Path
from collections import Counter
import numpy as np
from accept import E,Z,D,need,digest
from typing import NamedTuple

# Local x forward, y left. Handle k and k+4 independently with exact opposite axes.
EPS=1.e-8
R=.16459
U=.11653/2
WH=[(.249,.29153),(.249,-.29153),(-.249,.29153),(-.249,-.29153)]
PARTS=('base','body','pad')
BOXES=[(.4625,.19,.12979,.33979),(.465,.35,.005,1.),(.485,.37,.005,1.)]
# All shape codes are ordinal. 0 clear, 1 within guard only, 2 nominal
# closed intersection within guard, 3 strict interior intersection.
def clip(poly,j,low,high):
    for s,u in ((1,low),(-1,high)):
        if not poly:return []
        out=[];a=poly[-1];av=s*(a[j]-u)
        for b in poly:
            bv=s*(b[j]-u)
            if (av>=0)!=(bv>=0):
                t=av/(av-bv)
                out.append((a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*(b[2]-a[2])))
            if bv>=0:out.append(b)
            a,av=b,bv
        poly=out
    return poly
def box(tri,l,h,w,z0,z1,e):
    p=clip(tri,0,l-e,h+e)
    if p:p=clip(p,1,-w-e,w+e)
    return bool(p and clip(p,2,z0-e,z1+e))
def cyl(tri,x,l,h,y,z0,z1,e):
    # Clip to axle width and the specified vertical slab, then test whether
    # the convex xz projection meets a radius-R capsule about [x+l,x+h].
    p=clip(tri,1,y-U-e,y+U+e)
    if p:p=clip(p,2,z0-e,z1+e)
    if not p:return False
    a,b=x+l,x+h;rr=(R+e)**2
    mid=clip(p,0,a,b)
    if mid and max(0.,min(t[2] for t in mid)-R,R-max(t[2] for t in mid))<=R+e:return True
    for edge,lo,hi in ((a,-1.e4,a),(b,b,1.e4)):
        seg=clip(p,0,lo,hi)
        if not seg:continue
        # Both reference endpoints lie on the clipping line. The closest
        # point in this half-plane always lies on the clipped boundary.
        for i,t in enumerate(seg):
            q=seg[i-1];u,v=t[0]-q[0],t[2]-q[2];s,j=q[0]-edge,q[2]-R
            den=u*u+v*v
            f=min(1.,max(0.,-(s*u+j*v)/den)) if den else 0.
            if (s+u*f)**2+(j+v*f)**2<=rr:return True
    return False
def grade(fn,*args):
    if not fn(*args,EPS):return 0
    if fn(*args,-EPS):return 3
    return 2 if fn(*args,0.) else 1
def band(x):
    return (min(q[0] for q in x),max(q[0] for q in x),min(q[1] for q in x),max(q[1] for q in x),
            min(q[2] for q in x),max(q[2] for q in x))
def obstacles(near,l,h):
    out=[0]*11;hits=[[] for _ in out]
    def mark(slot,c,id):
        if c:
            out[slot]=max(out[slot],c)
            hits[slot].append((id,c))
    for idx,tri,(x0,x1,y0,y1,z0,z1) in near:
        if x0>h+.485+EPS or x1<l-.485-EPS or y0>.37+EPS or y1<-.37-EPS:continue
        if z1>=.005-EPS and z0<=1.+EPS:
            for slot,(a,w,low,high) in enumerate(BOXES):
                if z1<low-EPS or z0>high+EPS or y0>w+EPS or y1<-w-EPS or x0>h+a+EPS or x1<l-a-EPS:continue
                mark(slot,grade(box,tri,l-a,h+a,w,low,high),idx)
        if z1<-EPS or z0>2*R+EPS:continue
        for n,(x,y) in enumerate(WH):
            if x0>x+h+R+EPS or x1<x+l-R-EPS or y0>y+U+EPS or y1<y-U-EPS:continue
            if z1>=.005-EPS:
                mark(n+3,grade(cyl,tri,x,l,h,y,.005,2*R),idx)
            if z0<=.005+EPS:
                mark(n+7,grade(cyl,tri,x,l,h,y,0.,.005),idx)
    return out,{str(i):v for i,v in enumerate(hits) if v}
# Covers for an entire line or strip, including its boundary, using the
# union of actual nonvertical faces. No closing or dilation of internal seams
# for the positive test. An outward buffer is used only for a failure proof.
P=ct.c_void_p;I=ct.c_int;Zf=ct.c_double;Cc=ct.c_byte
lib=ct.CDLL('libgeos_c.so.1');lib.GEOS_init_r.restype=P;ctx=lib.GEOS_init_r()
def bind(n,result,*args):
    f=getattr(lib,'GEOS'+n+'_r');f.argtypes=[P,*args];f.restype=result;return f
parse=bind('GeomFromWKT',P,ct.c_char_p)
union=bind('UnaryUnion',P,P)
destroy=bind('Geom_destroy',None,P)
prep=bind('Prepare',P,P)
freeprep=bind('PreparedGeom_destroy',None,P)
cover=bind('PreparedCovers',Cc,P,P)
buff=bind('Buffer',P,P,Zf,I)
valid=bind('isValid',Cc,P)
def geom(text):
    g=parse(ctx,text.encode());need(g,'WKT parse');return g
def proj(poly):
    return 'POLYGON(('+','.join('%.17g %.17g'%(v[0],v[1]) for v in [*poly,poly[0]])+'))'
class Surface:
    def __init__(self,faces):
        a=geom('GEOMETRYCOLLECTION('+','.join(proj(list(p)) for p in faces)+')')
        self.u=union(ctx,a);destroy(ctx,a)
        need(self.u and valid(ctx,self.u)==1,'invalid original surface')
        self.ext=buff(ctx,self.u,2*EPS,8);need(self.ext and valid(ctx,self.ext)==1,'invalid outer support bound')
        self.basic=prep(ctx,self.u);self.full=prep(ctx,self.ext);need(self.basic and self.full,'prepare floor')
    def close(self):
        for p in (self.basic,self.full):freeprep(ctx,p)
        for p in (self.u,self.ext):destroy(ctx,p)
    def check(self,patch,outer=False):
        p=geom(patch)
        try:
            ok=cover(ctx,self.full if outer else self.basic,p)
            need(ok in (0,1),'topology failure')
            return bool(ok)
        finally:destroy(ctx,p)
def footprint(x,y,c,s,u,v,l,h,e):
    a=u+l-e if l<h or e>0 else u+l
    b=u+h+e if l<h or e>0 else u+h
    w=U+e
    def point(i,j):return (x+c*i-s*j,y+s*i+c*j)
    if a==b:
        return 'LINESTRING(%.17g %.17g,%.17g %.17g)'%(*point(a,v-w),*point(a,v+w))
    return proj([point(a,v-w),point(b,v-w),point(b,v+w),point(a,v+w)])
class Scene:
    def __init__(self,scene,xy):
        self.n=scene
        f=[Path(line.split('  ')[1]) for line in (E/'GEOMETRY.sha256').read_text().splitlines()]
        path=f[0 if scene=='indoor' else 1]
        world=f[3 if scene=='indoor' else 6]
        z=Z[scene]
        car=ET.parse(world).getroot().find('world/model[@name="scout_lab"]')
        need(list(map(float,car.findtext('pose').split()))==[0.,0.,z,0.,0.,0.],'frame model')
        shapes=car.findall('link/collision')
        need(len(shapes)==5 and shapes[0].findtext('geometry/box/size')=='0.925 0.380 0.210','collision model')
        need(list(map(float,shapes[0].findtext('pose').split()))==[0.,0.,.23479,0.,0.,0.],'box pose')
        wheels=set()
        for w in shapes[1:]:
            u,v,h,r,t,yaw=map(float,w.findtext('pose').split());wheels.add((u,v))
            need(abs(h-R)<1.e-14 and abs(abs(r)-1.5707963267948966)<1e-10 and t==yaw==0 and
                 float(w.findtext('geometry/cylinder/radius'))==R and float(w.findtext('geometry/cylinder/length'))==2*U,'wheel')
        need(wheels==set(WH),'wheel centres')
        orig=np.fromfile(path,dtype='<f8').reshape(-1,3,3)
        need(np.isfinite(orig).all() and len(orig)==(211832 if scene=='indoor' else 13880),'mesh')
        orig[:,:,2]-=z
        low=orig.min(1);high=orig.max(1)
        # .8 m exceeds padded corner radius plus the longest movement, .668 m.
        need(hypot(.485,.37)+.04*sqrt(2.)+.000001<.8,'crop too small')
        idx=np.flatnonzero((low[:,:2]<=xy.max(0)+.8).all(1)&(high[:,:2]>=xy.min(0)-.8).all(1)&(low[:,2]<=1.+EPS))
        mesh=orig[idx];low=low[idx];high=high[idx]
        cross=np.cross(mesh[:,1]-mesh[:,0],mesh[:,2]-mesh[:,0])
        nz=abs(cross[:,2]);v=nz>1e-13
        # Explicitly test applicability on this blind crop. It contains only
        # near-horizontal valid/low floors and vertical walls at wheel heights.
        # A new scene or a sloping face is rejected, never coerced to horizontal.
        near_floor=v&(low[:,2]<=.20+EPS)
        good=near_floor&(low[:,2]>-.02+EPS)&(high[:,2]<.02-EPS)
        below=near_floor&(high[:,2]<-.02-EPS)
        need(np.array_equal(good|below,near_floor) and np.max(high[near_floor,2]-low[near_floor,2])<1e-9,'ambiguous elevation mask')
        need(np.min(nz[near_floor])>1e-9 and np.max(nz[~v],initial=0.)<=1.e-13,'normal gap')
        # Faces rejected by the old determinant convention are checked by
        # obstacle solids regardless. Bound their XY thickness separately.
        lengths=np.linalg.norm(np.roll(mesh[:,:,:2],-1,axis=1)-mesh[:,:,:2],axis=2).max(1)
        thickness=nz/np.maximum(lengths,1.e-50)
        need(np.max(thickness[~v],initial=0.)<EPS,'near-vertical face ambiguity')
        self.valid=Surface(mesh[good]);self.any=Surface(mesh[near_floor])
        self.ids=idx;self.mesh=mesh;self.lo=low;self.hi=high;self.ng=near_floor
        self.info=dict(triangles=len(orig),crop=len(idx),floor_faces=int(good.sum()),lower_faces=int(below.sum()),
          max_excluded_xy_thickness_m=float(np.max(thickness[~v],initial=0.)),ignored_vertical_height_test=int((~v).sum()),
          ground_height_bounds_m=[float(low[good,2].min()),float(high[good,2].max())],
          below_height_bounds_m=[float(low[below,2].min()),float(high[below,2].max())] if below.any() else None,
          source=digest(path),model=digest(world),z=z)
    def close(self):self.valid.close();self.any.close()
    def local(self,i,j):
        xy=np.array([i,j])*.04
        keep=(self.lo[:,:2]<=xy+.8).all(1)&(self.hi[:,:2]>=xy-.8).all(1)
        a=self.mesh[keep].copy();a[:,:,:2]-=xy
        return self.ids[keep],a,self.ng[keep]
    def direction(self,i,j,k,chunk):
        idx,g,ground=chunk
        dx,dy=D[k];scale=hypot(dx,dy);c,s=dx/scale,dy/scale
        x,y=i*.04,j*.04;ds=scale*.04
        t=g.copy();t[:,:,:2]=g[:,:,:2]@np.array([[c,-s],[s,c]])
        obs=[]
        for id,tri in zip(idx,t.tolist()):
            dims=band(tri)
            if dims[5]<-EPS or dims[4]>1.+EPS:continue
            # Exact lower-band rejection for near-floor horizontal faces:
            # handled separately from obstacles, with their original triangles.
            obs.append((int(id),tri,dims))
        samples=ground_checks(t[ground],ds)
        reports=[]
        for q,(l,h) in enumerate(((0.,0.),(0.,ds),(ds,ds))):
            solids,hits=obstacles(obs,l,h)
            floors=[];absent=[]
            for w,(u,v) in enumerate(WH):
                outer=footprint(x,y,c,s,u,v,l,h,EPS)
                if self.valid.check(outer):
                    state,void=0,0
                else:
                    small=footprint(x,y,c,s,u,v,l,h,-EPS)
                    state=1 if self.valid.check(small,True) else 3
                    void=0 if self.any.check(outer) else 1 if self.any.check(small,True) else 3
                floors.append(state);absent.append(void)
            reports.append(dict(s=solids,f=floors,g=absent,h=hits,p=samples[q]))
        return reports
def ground_checks(tri,d):
    # Independently sample 12 original and 8 outer positions at <=15 mm.
    n=ceil(d/.015)
    if not len(tri):return [[20,0,None,None],[20*(n+1),0,None,None],[20,0,None,None]]
    xy=np.array([(u+frac*d,v+dy) for frac in np.linspace(0.,1.,n+1) for u,v in WH for dy in (-U,-.05,0.,.05,U)])
    a=tri[:,0];u=tri[:,1]-a;v=tri[:,2]-a
    det=u[:,0]*v[:,1]-v[:,0]*u[:,1]
    need(np.min(abs(det))>1.e-13,'invalid support normal')
    x,y=(xy[:,None,:]-a[None,:,:2]).transpose(2,0,1)
    du=(x*v[:,1]-y*v[:,0])/det;dv=(u[:,0]*y-u[:,1]*x)/det
    z=a[:,2]+du*u[:,2]+dv*v[:,2]
    z=np.max(np.where((du>=-1e-9)&(dv>=-1e-9)&(du+dv<=1.+1e-9)&(z<=.2),z,-np.inf),axis=1).reshape(-1,20)
    def stats(q):
        r=q[np.isfinite(q)]
        return [q.size-r.size,int((np.abs(r)>.02).sum()),float(r.min()) if r.size else None,float(r.max()) if r.size else None]
    return [stats(z[0]),stats(z),stats(z[-1])]
