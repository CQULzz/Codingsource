"""C71 navigation's read-only map boundary; no file access, publication or inference."""
from dataclasses import dataclass
from math import isfinite
from ..n39.terrain import need,S

def integer(x):
    return type(x) is int
def scalar(x):
    return type(x) in (float,int) and isfinite(x)
def cells(s):
    a=frozenset(tuple(v) for v in s)
    need(all(len(q)==2 and all(integer(i) for i in q) for q in a),'integer world cells')
    return a

@dataclass(frozen=True)
class Delivered:
    """Use only via a producer binding. Unannounced values must never be returned by lookup.
    lookup((gx,gy,k,gate),now_ns) -> (reason, value_or_None). active() checks current version.
    """
    token:str
    parent:object
    run_id:str
    scene:str
    frame_id:str
    rig:str
    root:tuple
    end_ns:int
    ready_ns:int
    origin:tuple
    bounds:tuple
    direct:frozenset
    veto:frozenset
    context:frozenset
    visited:object
    lookup:object
    active:object
    kind:str
    cell:float=S
    unvisited:object=None

    def __post_init__(self):
        for s in (self.token,self.run_id,self.scene,self.rig,self.frame_id):
            need(type(s) is str and bool(s),'missing identity')
        need(self.parent is None or type(self.parent) is str and self.parent and self.parent!=self.token,'parent')
        need(self.kind in ('unit','T70') and self.cell==S,'source / resolution')
        need(len(self.root)==4 and all(scalar(i) for i in self.root[:3]) and integer(self.root[3])
             and self.root[3] in (-1,0,1),'actual pose and incoming gear')
        need(all(integer(t) for t in (self.ready_ns,self.end_ns)) and 0<=self.end_ns<=self.ready_ns,'delivery clock')
        need(len(self.origin)==2 and all(scalar(t) for t in self.origin),'centre of world cell (0,0)')
        l,b,r,t=self.bounds
        need(all(integer(x) for x in self.bounds) and l<=r and b<=t,'inclusive index bounds')
        for name in ('origin','root','bounds'):
            object.__setattr__(self,name,tuple(getattr(self,name)))
        for name in ('direct','veto','context','visited','unvisited'):
            v=getattr(self,name)
            if name in ('visited','unvisited') and v is None:continue
            object.__setattr__(self,name,cells(v))
        need(not self.direct.intersection(self.veto) and callable(self.active) and callable(self.lookup),'support/seal')

    def valid(self,token,now):
        return self.token==token and integer(now) and now>=self.ready_ns and self.active() is True

    def supply(self,q):
        i,j=q;l,b,r,t=self.bounds
        if not(l<=i<=r and b<=j<=t):return 'outside'
        if q in self.veto:return 'wall'
        if q not in self.direct:return 'support'
        return 'pass'

    def read(self,key,now):
        i,j,k,z=key
        s=self.supply((i,j))
        if s!='pass':return 'front_'+s,None
        if (i,j) not in self.context:return 'context',None
        reason,value=self.lookup(key,now)
        if reason!='pass' and reason!='low':
            need(type(reason) is str and reason and value is None,'unverified delivery')
            return reason,None
        need(scalar(value) and 0<=value<=1,'invalid score')
        answer='pass' if value>=z/100 else 'low'
        need(answer==reason,'threshold disagreement')
        return answer,value

