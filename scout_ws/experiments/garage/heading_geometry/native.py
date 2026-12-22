"""Continuous horizontal slab clearances and tread support. No planning dependencies."""
from ledger import F, H, D, WS, need, read, lock, digest, save, at, invert, m
import ctypes as C
from functools import lru_cache
from itertools import product
from contextlib import contextmanager
import xml.etree.ElementTree as ET
import heapq
import numpy as np
from importlib.util import spec_from_file_location,module_from_spec

EPS=1e-8
TOL=.000095
LOW=-.006843209
TIRE=.11653/2
WHEELS=list(product([.249,-.249],[.29153,-.29153]))
BANDS={'body':(.005,1.),'padded':(.005,1.),'base':(.12979,.33979),'wheel_boxes':(.005,.32918)}
BOXES={'body':[(0.,0.,.465,.35)],'padded':[(0.,0.,.485,.37)],'base':[(0.,0.,.4625,.19)],
       'wheel_boxes':[(u,v,.16459,TIRE) for u,v in WHEELS]}
RADIUS={name:max(m.hypot(abs(x)+u,abs(y)+v) for x,y,u,v in boxes) for name,boxes in BOXES.items()}
def model(path):
    world=ET.parse(path).getroot().find('world')
    car=world.find('model[@name="scout_lab"]')
    def vec(obj,k):return list(map(float,obj.findtext(k).split()))
    need(car.findtext('static')=='true' and vec(world,'gravity')==[0,0,0] and vec(car,'pose')==[0,0,F,0,0,0],'wrong vehicle')
    parts=car.findall('link/collision')
    box=next(c for c in parts if c.find('geometry/box') is not None)
    need(vec(box,'pose')==[0,0,.23479,0,0,0] and vec(box,'geometry/box/size')==[.925,.380,.210],'base size')
    wheels=[]
    for c in parts:
        geo=c.find('geometry/cylinder')
        if geo is None:continue
        x,y,z,r,p,h=vec(c,'pose')
        need(abs(abs(r)-m.pi/2)<1e-10 and p==h==0 and float(geo.findtext('radius'))==.16459 and abs(z-.16459)<1e-15 and float(geo.findtext('length'))==TIRE*2,'wheel')
        wheels.append((x,y))
    need(sorted(wheels)==sorted(WHEELS),'wheel locations')
    return dict(world=digest(path),z=F,box_dimensions=vec(box,'geometry/box/size'),wheel_centres_xy=wheels,
                wheel_radius=.16459,wheel_width=TIRE*2,relative_z_bands=BANDS,body_frame_rectangles_cx_cy_hx_hy=BOXES,
                ground_z=[F,LOW],numeric_guard_m=EPS,rotation_tolerance_m=TOL,collision_shapes=len(parts))

# Closed-set operations in the system GEOS C library. A clipped triangle may
# project to a point or a segment. Preserve it as a convex hull of its vertices.
lib=C.CDLL('libgeos_c.so.1')
P=C.c_void_p;U=C.c_uint;I=C.c_int;B=C.c_byte;Z=C.c_double;S=C.c_char_p
def bind(s,ret,*arg):
    f=getattr(lib,'GEOS'+s+'_r');f.argtypes=[P,*arg];f.restype=ret
    return f
lib.GEOS_init_r.restype=P;lib.GEOS_init_r.argtypes=[]
ctx=lib.GEOS_init_r();need(ctx,'GEOS init')
parse=bind('GeomFromWKT',P,S)
destroy=bind('Geom_destroy',None,P)
combine=bind('UnaryUnion',P,P)
hull=bind('ConvexHull',P,P)
dist=bind('Distance',I,P,P,C.POINTER(Z))
covers=bind('Covers',B,P,P)
nearest=bind('NearestPoints',P,P,P)
coord=bind('CoordSeq_getXY',I,P,U,C.POINTER(Z),C.POINTER(Z))
free_seq=bind('CoordSeq_destroy',None,P)
def make(wkt):
    p=parse(ctx,wkt.encode())
    need(p,'WKT')
    return p
@contextmanager
def own(wkt):
    g=make(wkt)
    try:yield g
    finally:destroy(ctx,g)
def xy(pts):return ','.join('%.17g %.17g'%(v[0],v[1]) for v in pts)
def polygon(pts):return 'POLYGON(('+xy([*pts,pts[0]])+'))'
def collect(polys):
    return polys[0] if len(polys)==1 else 'GEOMETRYCOLLECTION('+','.join(polys)+')'
def distance(a,b):
    x=Z()
    need(dist(ctx,a,b,C.byref(x))==1,'GEOS distance')
    return x.value
def closest(a,b):
    seq=nearest(ctx,a,b);need(seq,'nearest')
    result=[]
    for i in (0,1):
        x,y=Z(),Z()
        need(coord(ctx,seq,i,C.byref(x),C.byref(y))==1,'nearest coords')
        result.append([x.value,y.value])
    free_seq(ctx,seq)
    return result
def rotate_rect(p,x,y,a,b):
    c,s=m.cos(p[2]),m.sin(p[2])
    return [(p[0]+u*c-v*s,p[1]+u*s+v*c) for u,v in ((x-a,y-b),(x+a,y-b),(x+a,y+b),(x-a,y+b))]
def sweep(p,d,w,name,t):
    mid=at(p,d,w,t)
    return collect([polygon(rotate_rect(mid,x,y,a+abs(d)/2,b)) for x,y,a,b in BOXES[name]])
def clip(poly,z,above):
    out=[]
    for i,b in enumerate(poly):
        a=poly[i-1]
        av=a[2]>=z if above else a[2]<=z
        bv=b[2]>=z if above else b[2]<=z
        if av!=bv:out.append(a+(b-a)*((z-a[2])/(b[2]-a[2])))
        if bv:out.append(b)
    return out
class Mesh:
    def __init__(self,files):
        self.info=model(files['scout.world'])
        self.info['mesh']=digest(files['gazebo_mesh.f64'])
        self.m=np.fromfile(files['gazebo_mesh.f64'],dtype='<f8').reshape(-1,3,3)
        need(self.m.shape==(211832,3,3) and np.isfinite(self.m).all(),'bad source geometry')
        self.lo=self.m.min(1);self.hi=self.m.max(1)
        self.faces={}
        self.surfaces=[]
        flat=np.flatnonzero((abs(self.m[:,:,2]-F)<1e-10).all(1))
        extra=np.flatnonzero((abs(self.m[:,:,2]-LOW)<1e-10).all(1))
        self.info['horizontal_counts']=[len(flat),len(extra)]
        for ids in (flat,np.r_[flat,extra]):
            faces=self.m[ids,:,:2]
            area=np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])
            polys=[polygon(v) for v in faces[area!=0]]
            with own(collect(polys)) as surface:
                union=combine(ctx,surface);need(union,'floor union')
                self.surfaces.append(union)
        mod=spec_from_file_location('sweep_geometry',files['check_sweep.py'])
        self.old=module_from_spec(mod);mod.loader.exec_module(self.old)
        self.gate=read(WS/'evidence/sim/door_preflight/geometry.json')['opening']
        self.info['opening']=self.gate
    def close(self):
        for g in [*self.faces.values(),*self.surfaces]:destroy(ctx,g)
    @lru_cache(None)
    def near(self,i,j,band,range_m):
        # Reuse an outward-rounded .25 m tile. Query may lie anywhere in it.
        x=i/4;y=j/4
        a,b=band
        return np.flatnonzero((self.lo[:,2]<=F+b)&(self.hi[:,2]>=F+a)&
            (self.lo[:,0]<=x+.25+range_m)&(self.hi[:,0]>=x-range_m)&
            (self.lo[:,1]<=y+.25+range_m)&(self.hi[:,1]>=y-range_m))
    def face(self,index,band):
        key=(index,band)
        if key not in self.faces:
            pts=clip(clip(self.m[index],F+band[0],True),F+band[1],False)
            need(len(pts),'invalid slab clip')
            with own('MULTIPOINT('+xy(pts)+')') as cloud:
                g=hull(ctx,cloud);need(g,'flat projection')
                self.faces[key]=g
        return self.faces[key]
    def targets(self,p,name,d):
        band=BANDS[name]
        radius=RADIUS[name]+abs(d)+EPS
        i,j=[m.floor(v*4) for v in p[:2]]
        # A centre distance upper bound comes from one witness footprint.
        # Later filtering can only discard a face with centre distance larger
        # than that upper bound plus the swept radius.
        with own(sweep(p,d,0.,name,.5)) as shape:
            for extent in [1.25,2.,4.,8.,16.,32.]:
                ids=self.near(i,j,band,extent)
                if not len(ids):continue
                lo=self.lo[ids,:2];hi=self.hi[ids,:2]
                d2=(np.maximum(np.maximum(lo-p[:2],np.array(p[:2])-hi),0.)**2).sum(1)
                ub=float('inf');out=[]
                for k in np.argsort(d2,kind='stable'):
                    if d2[k]>(ub+radius)**2:break
                    idx=int(ids[k]);face=self.face(idx,band)
                    ub=min(ub,distance(shape,face));out.append((idx,face))
                if ub+radius<extent:return out
        raise ValueError('could not bound nearby obstacles')
    def clearance(self,p,d,w,name):
        near=self.targets(p,name,d)
        calls=0
        def eval_at(t):
            nonlocal calls
            calls+=1
            with own(sweep(p,d,w,name,t)) as a:
                return min((distance(a,b),idx,t) for idx,b in near)
        best=eval_at(.5)
        if w:
            best=min(best,eval_at(0.),eval_at(1.))
            heap=[]
            def add(lo,hi):
                nonlocal best
                mid=(lo+hi)/2
                z=eval_at(mid)
                best=min(best,z)
                error=2*RADIUS[name]*m.sin((hi-lo)*abs(w)/4)
                heapq.heappush(heap,(max(0.,z[0]-error),lo,hi))
            add(0.,1.)
            while best[0]-heap[0][0]>TOL and calls<50000:
                _,a,b=heapq.heappop(heap)
                add(a,(a+b)/2);add((a+b)/2,b)
            lower=heap[0][0]
        else:lower=best[0]
        ub,idx,t=best
        with own(sweep(p,d,w,name,t)) as shape:
            pair=closest(shape,self.face(idx,BANDS[name]))
        need(abs(m.dist(*pair)-ub)<1e-7 and lower<=ub+EPS,'distance certificate')
        return dict(bounds_m=[max(0.,lower-EPS),ub+EPS],face=idx,xy_vehicle_obstacle=pair,
                   witness_turn_fraction=t if w else None,method='turn_bound' if w else 'exact_swept_rectangle',
                   samples=calls,intersects=ub==0.,confirmed_clear=lower>EPS,within_tolerance=ub-lower<=TOL)
    def tread(self,p,d,w):
        # Cover the swept contact lines by strips. For a turn, each strip
        # contains its middle radial line plus the largest local arc chord.
        n=max(1,m.ceil((abs(d)+RADIUS['padded']*abs(w))/.015))
        strips=[]
        for k in range(n if w else 1):
            mid=at(p,d,w,(k+.5)/n if w else .5)
            for x,y in WHEELS:
                e=2*m.hypot(x,abs(y)+TIRE)*m.sin(abs(w)/(4*n)) if w else 0.
                a,b=abs(d)/2+e,TIRE+e
                if a: strips.append(polygon(rotate_rect(mid,x,y,a,b)))
                else:
                    pts=rotate_rect(mid,x,y,0.,b);strips.append('LINESTRING('+xy([pts[0],pts[2]])+')')
        checks=[True,True]
        for strip in strips:
            with own(strip) as g:
                for j,a in enumerate(self.surfaces):
                    ok=covers(ctx,a,g)
                    need(ok in (0,1),('floor coverage',ok,p,d,w))
                    checks[j]=checks[j] and bool(ok)
        ids=self.near(m.floor(p[0]*4),m.floor(p[1]*4),(-.5,.20),1.)
        tri=self.m[ids]
        # Keep the old 12 and label 8 extra outer-edge samples explicitly.
        extra=np.array([(x,y+s*TIRE) for x,y in WHEELS for s in (-1,1)])
        offsets=np.concatenate((self.old.WHEELS,extra))
        poses=[at(p,d,w,i/n) for i in range(n+1)] if (d or w) else [p]
        points=np.vstack([offsets@self.old.rotation(z).T+np.array([x,y]) for x,y,z in poses])
        a=tri[:,0];u=tri[:,1]-a;v=tri[:,2]-a;det=np.cross(u,v)[:,2]
        ok=np.abs(det)>1e-13
        a,u,v,det=a[ok],u[ok],v[ok],det[ok]
        need(len(a),'no nearby faces')
        dx,dy=(points[:,None,:]-a[None,:,:2]).transpose(2,0,1)
        s=(dx*v[:,1]-dy*v[:,0])/det;t=(dy*u[:,0]-dx*u[:,1])/det
        dz=a[:,2]+s*u[:,2]+t*v[:,2]-F
        inside=(s>=-1e-9)&(t>=-1e-9)&(s+t<=1.+1e-9)&(dz<=.20)
        raw=np.max(np.where(inside,dz,-np.inf),axis=1).reshape(len(poses),20)
        def stats(z):
            finite=z[np.isfinite(z)]
            return dict(probes=z.size,missing=z.size-finite.size,bad=int((np.abs(finite)>.02).sum()),
                      dz_m=[float(finite.min()),float(finite.max())] if len(finite) else None)
        return dict(primary_floor_covers=bool(checks[0]),both_levels_cover=bool(checks[1]),
               strip_count=len(strips),padded_for_pivot=bool(w),original_positions=stats(raw[:,:12]),tyre_edges=stats(raw[:,12:]))
    def run(self,p,d,w):
        need(not(d and w) and abs(d)<.10001 and abs(w)<.1571,'motion model')
        out={name:self.clearance(p,d,w,name) for name in BOXES}
        out['ground']=self.tread(p,d,w)
        # Bound the Euclidean gap to the finite task opening (not an obstacle).
        # Disjoint circumscribed disks provide a cheap lower bound.
        x,y=p[:2];g=self.gate
        x0,x1=g['x_m'];y0,y1=g['y_m']
        out['opening_disk_gap_lower_m']=max(0.,m.hypot(max(x0-x,x-x1,0.),max(y0-y,y-y1,0.))-RADIUS['padded']-abs(d)-EPS)
        out['full_clear']=bool(out['padded']['confirmed_clear'] and out['ground']['both_levels_cover'] and
            not any(out['ground'][k][a] for k in ('original_positions','tyre_edges') for a in ('missing','bad')))
        return out
def main():
    files=lock()
    source=D/'ledger.json';need(digest(source)=='6ab1008239908fc548df54974f849cee8e8c621910f70d8d4e308e393ad15227','ledger')
    logs=read(source);raw=logs['intervals']
    env=Mesh(files)
    cases=[];nominal=[];roles={}
    try:
        cache={}
        for r in raw:
            k=(*r['start'],r['d'],r['w'])
            if k not in cache:cache[k]=env.run(r['start'],r['d'],r['w'])
            cases.append(dict(arm=r['arm'],v=r['v'],checks=cache[k]))
            for pair in r['pairs']:
                for tag in ['A','B','B_s2']:
                    if tag in pair:roles.setdefault(tuple(pair[tag]['key']),set()).add(tag)
        print('measured',len(cases),'distinct geometry',len(cache),'unique probe keys',len(roles),flush=True)
        for q,types in sorted(roles.items()):
            for mode in ['grid','metric']:
                start=invert(q,mode);ds=H*m.sqrt(2.)
                nominal.append(dict(key=q,roles=sorted(types),inverse=mode,start=start,d=ds,end=at(start,ds,0.,1.),
                              initial=env.run(start,0.,0.),full=env.run(start,ds,0.)))
        save(D/'surfaces.json',dict(input_sha256=digest(source),geometry=env.info,actual=cases,probes=nominal))
    finally:env.close()
if __name__=='__main__':main()
