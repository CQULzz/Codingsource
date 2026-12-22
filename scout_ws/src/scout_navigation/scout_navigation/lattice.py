"""Static 4-cm evidence to body/heading layers. Pure CPU. No I/O, sensors or dispatch."""
from functools import lru_cache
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
@lru_cache(maxsize=64)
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

def next_state(u,c):
    if c=='W':return u
    return (*step(u[:3],c),1 if c=='F' else -1 if c=='R' else u[3])
