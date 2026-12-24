"""Same controls as the persistent graph. Fast motion clusters and a bounded hybrid connector."""
from math import cos,sin,remainder,hypot,pi,floor
from heapq import heappush,heappop
from collections import Counter
from functools import lru_cache
from itertools import product
from . import lattice as T
from .lattice import next_state, ns as cost

PH = (0., 0.)

def hit(u,t):
    return u[:3]==t[:3] and (t[3] is None or u[3]==t[3])

@lru_cache(256)
def spin(h,k):
    p=(k-h)%16;m=(h-k)%16
    return min(sum(cost((h+i)%16,'+') for i in range(p)),sum(cost((h-i)%16,'-') for i in range(m)))
def lower(p,t):
    # Each translational atom costs at least this fraction of its Euclidean length.
    return int(39999998*hypot(p[0]-t[0],p[1]-t[1]))+spin(p[2],t[2])


@lru_cache(256)
def turns(a,b):
    return ('',) if a==b else ('+'*((b-a)%16),'-'*((a-b)%16))
def legs(s,t,elbows=True):
    dx=t[0]-s[0];dy=t[1]-s[1]
    if not dx and not dy:
        yield ()
        # A commanded opposite gear still requires a real translation.
        return
    for i,(a,b) in enumerate(T.V):
        if a*dy==b*dx:
            n=(dx//a if a else dy//b)
            if n>0:yield ((i,n),)
        if not elbows:continue
        for j,(c,d) in enumerate(T.V):
            det=a*d-b*c
            if not det:continue
            n,r=divmod(dx*d-dy*c,det);m,q=divmod(a*dy-b*dx,det)
            if not r and not q and n>0 and m>0:yield ((i,n),(j,m))
@lru_cache(maxsize=256)
def _turn_prices(h, k):
    return tuple((word, quote((0, 0, h), word)) for word in turns(h, k))


def _priced_cluster(s, t, elbows=True):
    """Exact integer nanoseconds. Only turns change heading within a leg."""
    opts = {}
    for shape in legs(s, t, elbows):
        for gears in product((1, -1), repeat=len(shape)):
            if t[3] is not None and (gears[-1] if gears else s[3]) != t[3]:
                continue
            h = s[2]
            parts = []
            for (i, n), g in zip(shape, gears):
                z = (i + (8 if g < 0 else 0)) % 16
                c = 'F' if g > 0 else 'R'
                parts.extend((_turn_prices(h, z), ((c*n, cost(z, c)*n),)))
                h = z
            parts.append(_turn_prices(h, t[2]))
            for chain in product(*parts):
                word = ''.join(part[0] for part in chain)
                opts[word] = (sum(part[1] for part in chain), len(shape))
    return opts


def cluster(s, t, elbows=True):
    return {w: k for w, (_, k) in _priced_cluster(s, t, elbows).items()}


def quote(s,w):
    total=0;h=s[2]
    for c in w:
        total+=cost(h,c)
        if c in '+-':h=(h+(1 if c=='+' else -1))%16
    return total

def quick(layer,s,t,prior=None,*,elbows=True,limit=None):
    opts=_priced_cluster(s,t,elbows)
    if prior is not None:opts[prior]=(quote(s,prior),-1)
    rows=sorted((dt,w,k) for w,(dt,k) in opts.items())
    beats=None;tried=0;work=0;denials={};bad=[];good=0;why=Counter()
    for dt,w,k in rows:
        if beats and dt>beats[0]:break
        if limit is not None and tried>=limit:break
        tried+=1;u=s;safe=1.
        for idx,c in enumerate(w):
            work+=1
            if not layer.ok(u,c):
                key=(*u[:3],c)
                if key not in denials:
                    denials[key]=layer.why(u,c)
                reason,detail=denials[key];why[reason]+=1
                if len(bad)<4:bad.append(dict(at=list(u),cmd=c,atom=idx,reason=reason,key=detail,ns=dt,word=w))
                break
            safe=min(safe,layer.risk(u,c));u=next_state(u,c)
        else:
            T.need(hit(u,t) and safe>=0,'candidate binding')
            good+=1
            z=(dt,-safe,w,k)
            if beats is None or z<beats:beats=z
    stats=dict(generated=len(rows),tried=tried,atom_checks=work,first_denials=bad,
               rejected=dict(why),valid_tried=good,prior_proposed=prior is not None)
    if beats is None:return None,stats
    dt,nm,w,k=beats
    stats.update(word=w,cost_ns=dt,margin=-nm,legs=k)
    return (dt,(w,) if w else ()),stats

def integrate(state,h,c):
    x,y,a=state;d,r=T.signed(h,c)
    return x+d*cos(a),y+d*sin(a),a+r
def bucket(xyz,h,g):
    x,y,a=xyz
    # Position buckets span 8 cm. Heading sectors are the actual 16 nonuniform heads.
    return (floor((x-PH[0])/.08+.25),floor((y-PH[1])/.08+.25),h,g)
def consistent(page,xyz,u):
    x,y,a=page.world(u[:3])
    T.need(hypot(xyz[0]-x,xyz[1]-y)<1e-9 and abs(remainder(xyz[2]-a,2*pi))<1e-10,'hybrid integration')
def hybrid(layer,s,t,*,cap,upper=None):
    """Continuous SE(2) lineage, coarse closed set and analytic straight/pivot shots.
    N39 headings and controls stay exact. Aliasing only prunes proposals, never proves failure.
    """
    p=layer.map;xyz=p.world(s[:3]);lab=bucket(xyz,*s[2:])
    q=[(lower(s,t),0,0,s,xyz,'')];labels={lab:(0,s)}
    pop=checks=aliases=shots=serial=turns_used=0;collision=None
    def finish(answer,reason):
        return answer,dict(used=True,status=reason,pops=pop,checked=checks,shots=shots,
              aliases=aliases,first_alias=collision,turn_expansions=turns_used,cap=cap,
              price_ns=answer[0] if answer else None,closed_labels=len(labels),bin_m=.08)
    while q:
        f,neg,_,u,x,w=heappop(q);d=-neg
        if labels.get(bucket(x,*u[2:]))!=(d,u):continue
        if upper is not None and f>=upper:return finish(None,'bounded')
        if hit(u,t):return finish((d,(w,) if w else ()),'landed')
        if pop>=cap:return finish(None,'budget')
        pop+=1
        # A finite set of exact terminal shots, with all checks including final real gear.
        if (u[0]-t[0])*(u[1]-t[1])==0 or (pop%8==1):
            a,r=quick(layer,u,t,elbows=False,limit=6)
            shots+=r['tried'];checks+=r['atom_checks']
            if a and (upper is None or a[0]+d<upper):
                z=u;y=x
                for c in ''.join(a[1]):
                    y=integrate(y,z[2],c);z=next_state(z,c);consistent(p,y,z)
                T.need(hit(z,t),'terminal shot')
                return finish((a[0]+d,((w,) if w else ())+a[1]),'shot')
        for c in T.CMDS:
            checks+=1
            if not layer.ok(u,c):continue
            y=integrate(x,u[2],c);v=next_state(u,c);consistent(p,y,v)
            nd=d+cost(u[2],c);nf=nd+lower(v,t)
            if upper is not None and nf>=upper:continue
            if hit(v,t):return finish((nd,(w+c,)),'landed')
            key=bucket(y,*v[2:]);old=labels.get(key)
            if old is not None:
                if old[1]!=v:
                    aliases+=1
                    if collision is None:collision=[list(old[1]),list(v)]
                if old[0]<=nd:continue
            labels[key]=(nd,v);serial+=1;turns_used+=c in '+-'
            heappush(q,(nf,-nd,serial,v,y,w+c))
    return finish(None,'binned_exhausted')
