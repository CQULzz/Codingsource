"""Pose ports, signed macro edges and exact query insertion. No target used at build time."""
from collections import defaultdict
from heapq import heappop,heappush
from math import hypot
from functools import lru_cache
from ..n39 import terrain as T
from ..n39.roadmap import arc
from ..n70.board import cost
from .guard import hit

@lru_cache(256)
def spin(h,k):
    p=(k-h)%16;m=(h-k)%16
    return min(sum(cost((h+i)%16,'+') for i in range(p)),sum(cost((h-i)%16,'-') for i in range(m)))
def lower(p,t):
    # Each translational atom costs at least this fraction of its Euclidean length.
    return int(39999998*hypot(p[0]-t[0],p[1]-t[1]))+spin(p[2],t[2])
def edge(p,w):
    return arc(p,w)
def record(bag,p,e):
    v,w,dt,g=e;k=(v,g)
    if v==p and not g:return
    old=bag[p].get(k)
    if old is None or (dt,w)<(old[2],old[1]):bag[p][k]=e

class Ports:
    """First suppress straight-only and spin-only interiors. Then eliminate one
    independent set of open 4-way poses, with every ordered incoming/outgoing pair."""
    def __init__(self,layer):
        self.grid=layer;self.out=out=layer.out
        self.core={p for p,row in out.items() if len(row)!=2 or (row[0][1] in 'FR')!=(row[1][1] in 'FR')}
        raw={p:tuple(self.rays(p,self.core)) for p in self.core}
        self.elided=set()
        for p in sorted(self.core):
            if len(out[p])==4 and all(v not in self.elided for v,w,d,g in raw[p]):
                self.elided.add(p)
        self.keep=self.core-self.elided
        bag=defaultdict(dict)
        for p in self.keep:
            for e in raw[p]:
                v,w,dt,g=e
                if v in self.elided:
                    for u,l,ds,z in raw[v]:
                        T.need(u in self.keep,'adjacent suppressed ports')
                        record(bag,p,(u,w+l,dt+ds,z or g))
                else:record(bag,p,e)
        self.graph={p:tuple(sorted(row.values())) for p,row in bag.items()}
        self.stats=dict(poses=len(self.keep),site_xy=len({p[:2] for p in self.keep}),
            unvisited_poses=sum(p[:2] not in layer.map.visited for p in self.keep),
            corridor_internal=len(out)-len(self.core),eliminated_intersections=len(self.elided),
            edges=sum(map(len,self.graph.values())),nonunit=sum(len(e[1])>1 for a in self.graph.values() for e in a))
    def rays(self,p,ends):
        for v,c in self.out.get(p,()):
            last=p;w=c
            while v not in ends:
                row=self.out[v]
                T.need(len(row)==2,'internal branching')
                u,l=row[0] if row[0][0]!=last else row[1]
                w+=l;last,v=v,u
            if v!=p:yield edge(p,w)
    def attach(self,s,t):
        # Link anchors and true final-shift predecessors to the already built graph.
        roots={s[:3],t[:3]}
        if t[3] is not None:
            for h in range(16):
                v=(*t[:2],h)
                roots.add(v);roots.add(T.step(v,'R' if t[3]==1 else 'F'))
        new=(roots & self.out.keys())-self.keep
        attach=self.core|new;added=defaultdict(dict)
        for v in new:
            for e in self.rays(v,attach):
                u,w,_,_=e
                record(added,v,e);record(added,u,edge(u,T.invert(w)))
        for v in list(added):
            if v not in self.elided:continue
            for e in self.rays(v,attach):
                u,w,_,_=e
                # Adjacent fully eliminated ports are impossible. A freshly split
                # interior attaches with its own rays, so no recursive expansion.
                record(added,v,e);record(added,u,edge(u,T.invert(w)))
        ext={p:tuple(sorted(a.values())) for p,a in added.items()}
        def nearby(p):
            yield from self.graph.get(p,())
            yield from ext.get(p,())
        return nearby,dict(inserted=len(new),overlay_edges=sum(map(len,ext.values())))
    def records(self):
        return {(p,w) for p,row in self.graph.items() for v,w,t,g in row}

def atomic(layer):
    def adj(p):
        for v,c in layer.out.get(p,()):
            yield v,c,cost(p[2],c),1 if c=='F' else -1 if c=='R' else 0
    return adj

def astar(adj,s,t,*,bound=None,cap=None,heuristic=True):
    """Positive integer price. A validated incumbent is a query arc, never a distance oracle."""
    top=(bound[0] if bound else 10**30);best={s:0};prev={}
    q=[(lower(s,t) if heuristic else 0,0,s)];pops=work=0
    def done(status,answer=None):
        return answer,dict(status=status,pops=pops,examined=work,labels=len(best),incumbent_ns=bound[0] if bound else None)
    while q:
        f,ng,u=heappop(q);d=-ng
        if best[u]!=d:continue
        if f>=top and bound:return done('certified_upper',bound)
        if hit(u,t):
            route=[];v=u
            while v!=s:v,w=prev[v];route.append(w)
            return done('goal',(d,tuple(route[::-1])))
        if cap is not None and pops>=cap:return done('budget')
        pops+=1
        for v,w,dt,g in adj(u[:3]):
            work+=1;b=(*v,g or u[3]);a=d+dt
            if a>=best.get(b,10**30):continue
            lb=a+(lower(b,t) if heuristic else 0)
            if bound and lb>=top:continue
            best[b]=a;prev[b]=(u,w);heappush(q,(lb,-a,b))
    return done('certified_upper',bound) if bound else done('exhausted')
