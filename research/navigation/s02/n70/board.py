"""C59 D. Exact N39 motion, no observation, control I/O or imported test data."""
from ..n39 import terrain as T
from ..n39.roadmap import expand
from math import sin,cos,pi,fsum
from functools import lru_cache
from hashlib import sha256
from heapq import heappop,heappush
from collections import defaultdict
S=(-16,-16,2,1)
XY=((86,0),(0,86))
PH=(.011,-.007)
DOMAIN=(-18,-18,104,104)
ACTIONS='FR+-'
COST={(h,c):T.ns(h,c) for h in range(16) for c in ACTIONS}
PACKET=100_000_000
MATERIAL=('LL','LT','TL','TT')
NAMES=MATERIAL+('UU','UL','LU','UT','TU','OO')+tuple(q+'_'+s for s in ('min','mean','max') for q in MATERIAL)
def axis(i,s,v):return (s,v) if i==0 else (v,s)
def region(x,y):
    if 32<=x<=55 and -10<=y<=10:return 0
    if 32<=y<=55 and -10<=x<=10:return 1
    return None
def support():
    return {(x,y) for x in range(-34,21) for y in range(-34,21)}|{axis(i,s,v) for i in (0,1) for s in range(21,141) for v in range(-10,11)}
DIRECT=frozenset(support())
def vertex(s,v,kind):
    T.need(kind in ('L','T') and 32<=s<=56 and -10<=v<=11,'bad board vertex')
    r=((s-32) if kind=='L' else (v+10))%8
    return .006*min(r,8-r)
@lru_cache(4)
def panel(i,kind):
    z={(s,v):vertex(s,v,kind) for s in range(32,57) for v in range(-10,12)}
    out={}
    for s in range(32,56):
        for v in range(-10,11):
            gx,gy=axis(i,(z[s+1,v]-z[s,v])/.04,(z[s,v+1]-z[s,v])/.04)
            row=[]
            for k in range(8):
                a=cos(k*pi/4);b=sin(k*pi/4)
                r=max(abs(gx*a+gy*b)/.20,abs(-gx*b+gy*a)/.10)
                row.append(1/(1+r*r))
            out[axis(i,s,v)]=(gx,gy,tuple(row))
    return out
def scores(name):
    T.need(name in NAMES,'version')
    kind,_,mode=name.partition('_')
    for i,r in enumerate(kind):
        if r=='U':continue
        if r=='O':
            for s in range(32,56):
                for v in range(-10,11):yield axis(i,s,v),(1.,)*8
        else:
            for xy,(_,__,vals) in panel(i,r).items():
                if mode:
                    m={'min':min(vals),'mean':fsum(vals)/8,'max':max(vals)}[mode]
                    vals=(m,)*8
                yield xy,vals
def page(name):
    values={(*p,k):1. for p in DIRECT if region(*p) is None for k in range(8)}
    values.update({(*p,k):z for p,line in scores(name) for k,z in enumerate(line)})
    visited={(S[0]+i,S[1]+j) for i,j in T.template(PH,S[2],'S','front')[0]}
    return T.Terrain('D-C59-'+name,DOMAIN,PH,DIRECT,(),values,visited,reference='front')
def requirement(p,c):
    x,y,h=p[:3]
    return tuple((x+i,y+j,k,t) for i,j,k,t in T.template(PH,h,c,'front')[1] if region(x+i,y+j)!=None)
def next_state(u,c):
    if c=='W':return u
    return (*T.step(u[:3],c),1 if c=='F' else -1 if c=='R' else u[3])
def cost(h,c):return 40_000_000 if c=='W' else COST[h,c]
def state_id(u):
    x,y,h,g=u
    T.need(-18<=x<=104 and -18<=y<=104 and 0<=h<16 and g in (-1,1),'invalid state')
    return (((y+18)*123+x+18)*16+h)*2+(g==1)
def state(a):
    b,g=divmod(a,2);b,h=divmod(b,16);y,x=divmod(b,123)
    return (x-18,y-18,h,2*g-1)
def fingerprint(edges):
    return sha256(repr(sorted(edges)).encode()).hexdigest()
def edges_of(layers):
    return {(*p,c) for p,l in layers.out.items() for v,c in l}
def veto(req,table):
    for x,y,k,t in req:
        if (x,y) not in table:return 'context'
        if table[x,y][k]<t/100:return 'low'
    return None
class Base:
    def __init__(self):
        p=page('OO');l=T.Layers(p)
        self.edges=edges_of(l);self.stats=l.stats();self.token=p.token
        self.readers={a:row for a in self.edges if (row:=requirement(a[:3],a[3]))}
        assert all((*T.step(a[:3],a[3]),T.invert(a[3])) in self.edges for a in self.edges)
        assert all(z in p.direct-p.visited for z in XY)
        assert l.can(S[:3]) and p.guard(S[:3])[0]=='pass'
        self.adj={u:tuple((v,c,COST[u[2],c]) for v,c in row) for u,row in l.out.items()}
    def remove(self,name):
        t=dict(scores(name))
        return {a for a,req in self.readers.items() if veto(req,t)}
    def graph(self,name):
        drop=self.remove(name)
        return {u:tuple(e for e in row if (*u,e[1]) not in drop) for u,row in self.adj.items()}
def arcs(adj,u):
    for v,c,t in adj.get(u[:3],()):
        yield (*v,1 if c=='F' else -1 if c=='R' else u[3]),c,t
def search(adj,s=S,terminal=None):
    d={s:0};par=defaultdict(list);n={s:1};q=[(0,s)]
    while q:
        a,u=heappop(q)
        if a!=d[u] or u[:2]==terminal:continue
        for v,c,t in arcs(adj,u):
            b=a+t;old=d.get(v,10**30)
            if b<old:
                d[v]=b;par[v]=[(u,c)];n[v]=n[u];heappush(q,(b,v))
            elif b==old:par[v].append((u,c));n[v]+=n[u]
    return d,par,n
def word(tab,v):
    z=[]
    while v in tab[1]:
        v,c=min(tab[1][v]);z.append(c)
    return ''.join(z[::-1])
def trace(w,u=S):
    t=0
    for c in w:
        v=next_state(u,c);dt=cost(u[2],c)
        yield u,c,v,t,t+dt
        u=v;t+=dt
def goal_labels(tab,xy):
    return [[u,tab[0][u],tab[2][u],word(tab,u)] for u in sorted(tab[0]) if u[:2]==xy]
def target(tab,xy):
    d,p,n=tab;labels=goal_labels(tab,xy)
    val=min((r[1] for r in labels),default=None)
    best=[u for u,t,_,w in labels if t==val];stack=best[:];seen=set(best);dag=[]
    while stack:
        v=stack.pop()
        for u,c in p.get(v,()):
            dag.append((u,c,v,d[u],d[v]))
            if u not in seen:seen.add(u);stack.append(u)
    return dict(xy=xy,first=labels,best_ns=val,best_states=best,n_best=sum(n[u] for u in best),
                tight=sorted(dag,key=lambda r:(r[3],r[0],r[1])),word=word(tab,min(best)) if best else None)
def packet(t):
    b=t//PACKET*PACKET
    return dict(motion_ns=t,commit_ns=b,strict_ready_last_ns=b-1)
def common(a,b):
    def rows(a):return {(tuple(u),c,tuple(v),s,t) for u,c,v,s,t in a['tight']}
    left,right=rows(a),rows(b);ans={S:(0,'',1)}
    for u,c,v,s,t in sorted(left&right,key=lambda r:r[3]):
        if u not in ans:continue
        assert ans[u][0]==s
        ans[v]=(t,ans[u][1]+c,ans.get(v,(0,'',0))[2]+ans[u][2])
    m=max(t for t,w,n in ans.values())
    return dict(**packet(m),last=[dict(u=u,word=w,n=n,choices=[sorted(c for p,c,*_ in group if p==u) for group in (left,right)])
                                for u,(t,w,n) in sorted(ans.items()) if t==m])
