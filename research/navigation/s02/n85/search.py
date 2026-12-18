"""Deterministic exact primary-price search on the finite signed graph; no I/O."""
from collections import defaultdict,OrderedDict
from heapq import heappush,heappop
from .masks import T,tile,need
from .transfer import accepts,choose,next_state
from ..n84.motion import time_ns

METHODS=('full','boundary','offset','first','one','spin','cover')
INF=10**30
class Exhausted(Exception):pass

class Budget:
    def __init__(self,n):
        need(type(n) is int and 0<=n<=120000,'finite pop budget')
        self.limit=n;self.local=self.outer=self.hits=self.offers=self.kept=0
    def take(self,inner=False):
        if self.local+self.outer>=self.limit:raise Exhausted
        if inner:self.local+=1
        else:self.outer+=1

def edges(grid,u,level):
    for c in T.CMDS:
        if grid.ok(u,c,level):
            yield next_state(u,c),T.ns(u[2],c),c

def path(pred,u):
    parts=[]
    while pred[u] is not None:
        v,w=pred[u];parts.append(w);u=v
    parts.reverse()
    return u,tuple(parts)

def local(grid,s,level,goals,meter):
    """All first crossings, no escape and re-entry inside this subproblem."""
    region=tile(s);prev={s:None};dist={s:0};q=[(0,s)]
    close=None;out={}
    while q:
        d,u=heappop(q)
        if d!=dist[u]:continue
        meter.take(True)
        if close is None and any(accepts(u,t) for t in goals):close=(u,d)
        for v,w,c in edges(grid,u,level):
            nd=d+w
            if tile(v)!=region:
                if v not in out or nd<out[v][0]:out[v]=(nd,u,c)
            elif nd<dist.get(v,INF):
                dist[v]=nd;prev[v]=u,c;heappush(q,(nd,v))
    groups=defaultdict(dict)
    for v,(price,u,c) in out.items():
        groups[v[:2]][v]=(price,''.join(path(prev,u)[1])+c)
    if close is not None:
        v,d=close;close=(d,v,''.join(path(prev,v)[1]))
    return dict(groups),close

class Overlay:
    """Price rows are keyed by the exact entry state; no incoming-row interchange."""
    def __init__(self,grid):
        self.grid=grid;self.cache=OrderedDict()
    def row(self,s,level,goals,meter):
        # Never use another query's terminal suffix.
        subset=tuple(t for t in goals if tile(t)==tile(s))
        key=level,s
        if not subset and key in self.cache:
            self.cache.move_to_end(key);meter.hits+=1
            return self.cache[key],None
        groups,stop=local(self.grid,s,level,subset,meter)
        if len(self.cache)>=8 and key not in self.cache:self.cache.popitem(last=False)
        self.cache[key]=groups
        return groups,stop

    def solve(self,entries,goals,level,method,cap):
        need(method in METHODS,'method')
        meter=Budget(cap);dist={};prev={};heap=[]
        for s,cmds in entries.items():
            if not self.grid.ok(s,'S',level):continue
            d=sum(time_ns(a) for a in cmds)
            dist[s]=d;prev[s]=None;heappush(heap,(d,s))
        if not heap:return dict(status='no_entry',work=vars(meter))
        best=None
        try:
            while heap:
                d,u=heappop(heap)
                if d!=dist[u]:continue
                if best and d>=best[0]:break
                meter.take()
                if any(accepts(u,t) for t in goals):
                    best=d,u,u,'';break
                if method=='full':
                    successors=edges(self.grid,u,level)
                else:
                    groups,direct=self.row(u,level,goals,meter)
                    if direct:
                        price,v,w=direct
                        if not best or price+d<best[0]:best=price+d,u,v,w
                    meter.offers+=sum(map(len,groups.values()))
                    rows=choose(self.grid,u,groups,goals,level,method)
                    successors=((v,price,w) for v,(price,w) in rows)
                for v,price,w in successors:
                    meter.kept+=1
                    nd=d+price
                    if nd<dist.get(v,INF) and (not best or nd<best[0]):
                        dist[v]=nd;prev[v]=u,w;heappush(heap,(nd,v))
        except Exhausted:
            return dict(status='budget',work=vars(meter),had_bound=best is not None)
        if not best:return dict(status='exhausted',work=vars(meter))
        d,u,t,last=best
        s,chain=path(prev,u)
        return dict(status='found',cost_ns=d,entry=s,end=t,lead=entries[s],
                    segments=chain+((last,) if last else ()),work=vars(meter))

