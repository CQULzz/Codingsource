"""Static 4-cm evidence to body/heading layers. Pure CPU. No I/O, sensors or dispatch."""
import math
from functools import lru_cache
from hashlib import sha256
from types import MappingProxyType
from math import pi,atan2,hypot,cos,sin,floor
S=.04; A=.485; B=.37
V=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
   (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
TH=tuple(atan2(y,x) for x,y in V)
BIN=tuple(floor(t*4/pi+.5)%8 for t in TH)
OFF=((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))
ALPHA=tuple((TH[(h+1)%16]-TH[h])%(2*pi) for h in range(16))
CMDS='FR+-'
BACK=str.maketrans('FR+-','RF-+')
def need(x,s):
    if not x:raise ValueError(s)
def invert(w):return w[::-1].translate(BACK)
def step(v,c):
    x,y,h=v
    if c in ('+','-'):return (x,y,(h+(1 if c=='+' else -1))%16)
    need(c in ('F','R'),'unsupported command')
    dx,dy=V[h];z=1 if c=='F' else -1
    return x+dx*z,y+dy*z,h
def signed(h,c):
    if c=='+':return 0.,ALPHA[h]
    if c=='-':return 0.,-ALPHA[(h-1)%16]
    need(c in ('F','R'),'travel command')
    return (1 if c=='F' else -1)*S*hypot(*V[h]),0.
def ns(h,c):
    d,a=signed(h,c)
    return round((abs(d)+abs(a)*2/pi)*1e9)
def _rect(px,py,t,a,b):
    u,v=cos(t),sin(t);q=.5*S;r=q*(abs(u)+abs(v))+1e-12
    rx=a*abs(u)+b*abs(v)+q+1e-12;ry=a*abs(v)+b*abs(u)+q+1e-12
    for j in range(-20,21):
        y=j*S-py
        if abs(y)>ry:continue
        for i in range(-20,21):
            x=i*S-px
            if abs(x)<=rx and abs(x*u+y*v)<=a+r and abs(y*u-x*v)<=b+r:yield i,j
def supercover(px,py,dx,dy):
    # Closed cells for a conservative tie at an exact cell boundary.
    for i in range(-3,4):
        for j in range(-3,4):
            lo,hi=0.,1.
            for o,d,c in ((px/S,dx,i),(py/S,dy,j)):
                if not d:
                    if abs(o-c)>.500000000001:lo=2.
                else:
                    a=(c-.5-o)/d;b=(c+.5-o)/d
                    lo=max(lo,min(a,b));hi=min(hi,max(a,b))
            if lo<=hi+1e-12:yield i,j
@lru_cache(256)
def template(phase,h,c,ref):
    x,y=phase;t=TH[h];k=BIN[h]
    need(abs(x)<.02 and abs(y)<.02,'phase not in signed local cell')
    body=set();keys=set()
    def gate(i,j,k,z):
        a,b=OFF[k] if ref=='front' else (0,0)
        keys.add((i+a,j+b,k,z))
    if c=='S':body=set(_rect(x,y,t,A,B))
    elif c in ('F','R'):
        dx,dy,_=step((0,0,h),c)
        body=set(_rect(x+S*dx/2,y+S*dy/2,t,A+S*hypot(dx,dy)/2,B))
        for i,j in supercover(x,y,dx,dy):gate(i,j,k,50)
    else:
        a=h if c=='+' else (h-1)%16
        dt=ALPHA[a]/12
        pad=2*hypot(A,B)*sin(dt/4)+1e-12
        for n in range(12):
            body.update(_rect(x,y,TH[a]+(n+.5)*dt,A+pad,B+pad))
        for z in (a,(a+1)%16):gate(0,0,BIN[z],65)
        # The maximum angle gap is < 45 degrees. Bin transitions therefore use only these channels.
    return tuple(sorted(body)),tuple(sorted(keys))
def bits(mask):
    while mask:
        bit=mask&-mask;yield bit.bit_length()-1;mask^=bit
def shift(mask,d):
    return mask>>d if d>=0 else mask<<(-d)
class Terrain:
    """Explicit page. score keys are ADMITTED context readings, not imputed. No default score.
    direct is current direct support, veto means hard obstacle; visited is supplied history only.
    bounds is a finite set of possible centres, independent of supplied support extent.
    """
    def __init__(self,version,bounds,phase,direct,veto,scores,visited=(),*,reference):
        need(reference in ('center','front') and isinstance(version,str) and version,'version/reference')
        self.version=version;self.phase=tuple(phase);self.ref=reference;self.bounds=tuple(bounds)
        lo,bo,hi,to=self.bounds
        need(all(type(z) is int for z in self.bounds) and lo<=hi and bo<=to,'bounds')
        need(len(self.phase)==2 and all(abs(z)<S/2 for z in self.phase),'chart')
        self.width=hi-lo+45;self.low=(lo-22,bo-22)
        self.direct=frozenset(direct);self.veto=frozenset(veto);self.visited=frozenset(visited)
        need(all(type(i) is int and type(j) is int for a in (self.direct,self.veto,self.visited) for i,j in a),'world coordinates')
        self.scores=MappingProxyType(dict(scores))
        need(all(type(i) is int and type(j) is int and type(k) is int and 0<=k<8 and
                 not isinstance(v,bool) and math.isfinite(v) and 0<=v<=1 for (i,j,k),v in self.scores.items()),'scores')
        self.origin=(lo,bo);self.dim=(hi-lo+1,to-bo+1)
        self.domain=self.pack((x,y) for y in range(bo,to+1) for x in range(lo,hi+1))
        self.free=self.pack(self.direct-self.veto)
        self.noveto=self.pack((i,j) for j in range(bo-22,to+23) for i in range(lo-22,hi+23) if (i,j) not in self.veto)
        token=sha256(repr((version,self.phase,self.bounds,reference,sorted(self.direct),sorted(self.veto),
                           sorted(self.visited),sorted(self.scores.items()))).encode())
        self.token=token.hexdigest()
    def index(self,x,y):return x-self.low[0]+(y-self.low[1])*self.width
    def xy(self,k):
        y,x=divmod(k,self.width);return x+self.low[0],y+self.low[1]
    def pack(self,pts):
        buf=bytearray((self.width*(self.dim[1]+44)+7)//8)
        for x,y in pts:
            if not (0<=x-self.low[0]<self.width and 0<=y-self.low[1]<self.dim[1]+44):continue
            j=self.index(x,y);buf[j>>3]|=1<<(j&7)
        return int.from_bytes(buf,'little')
    def world(self,v):return self.phase[0]+S*v[0],self.phase[1]+S*v[1],TH[v[2]]
    def at(self,pose):
        # The conversion is an equality test for the explicit embedding, never a snap.
        x,y,t=pose
        i=round((x-self.phase[0])/S);j=round((y-self.phase[1])/S)
        for h,z in enumerate(TH):
            if (x,y)==self.world((i,j,h))[:2] and math.remainder(t-z,2*pi)==0:return i,j,h
        raise ValueError('outside chart: requires separately verified connector')
    def guard(self,v,c='S',*,mode='full'):
        """Audit directly in absolute coordinates, not by consulting precomputed bits."""
        x,y,h=v;lo,bo,hi,to=self.bounds
        u=v if c=='S' else step(v,c)
        if any(not(lo<=p[0]<=hi and bo<=p[1]<=to) for p in (v,u)):return 'domain',None
        body,g=template(self.phase,h,c,self.ref)
        pending=None
        for i,j in body:
            p=x+i,y+j
            if p in self.veto:return 'wall',p
            if p not in self.direct:pending=('support',p)
        for i,j,k,t in g:
            p=x+i,y+j
            if p in self.veto:return 'source_wall',p
            if p not in self.direct:pending=('source',p)
            z=self.scores.get((*p,k))
            if z is None:pending=('context',(*p,k))
            elif mode!='nodir' and z<t/100:return 'low',(*p,k,t,z)
        return pending or ('pass',None)
class Layers:
    """Translation invariant footprint masks, charged in the map build. Stop, straight and pivot are separate."""
    def __init__(self,page,mode='full'):
        need(mode in ('full','optimistic','nodir'),'policy');self.map=page;self.mode=mode
        H=page.noveto if mode=='optimistic' else page.free
        W=page.width;dm=page.domain
        eligible={}
        for k in range(8):
            known=page.pack((i,j) for i,j,l in page.scores if l==k)
            for b in (50,65):
                low=page.pack((i,j) for (i,j,l),z in page.scores.items() if l==k and z<b/100)
                eligible[k,b]=H & (known if mode!='optimistic' else H) & (~low if mode!='nodir' else H)
        def erosion(h,c):
            body,gate=template(page.phase,h,c,page.ref)
            mask=dm
            for i,j in body:
                mask&=shift(H,i+j*W)
                if not mask:return 0
            for i,j,k,t in gate:mask&=shift(eligible[k,t],i+j*W)
            return mask
        self.stop=[erosion(i,'S') for i in range(16)]
        self.masks={};self.poses={};self.out={}
        for h,(dx,dy) in enumerate(V):
            for c in CMDS:
                i,j,k=step((0,0,h),c)
                mask=erosion(h,c)&self.stop[h]&shift(self.stop[k],i+W*j)
                self.masks[h,c]=mask
                for b in bits(mask):
                    p=(*page.xy(b),h);self.out.setdefault(p,[]).append((step(p,c),c))
        for (h,c),a in self.masks.items():
            i,j,k=step((0,0,h),c)
            need(a==shift(self.masks[k,invert(c)],i+W*j)&dm,'asymmetric guard')
        self.out={k:tuple(v) for k,v in self.out.items()}
    def can(self,p):
        x,y,h=p;l,b,r,t=self.map.bounds
        return l<=x<=r and b<=y<=t and 0<=h<16 and bool((self.stop[h]>>self.map.index(x,y))&1)
    def stats(self):
        return dict(stop=sum(a.bit_count() for a in self.stop),moving=len(self.out),
                    moves={c:sum(self.masks[h,c].bit_count() for h in range(16)) for c in CMDS})
