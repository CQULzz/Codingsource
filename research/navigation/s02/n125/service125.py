"""N125/1. Pure offline mathematical layers, no registered Page, actuator or sensor."""
from dataclasses import dataclass
from types import MappingProxyType
from math import hypot, isfinite
from research.leader.s02.c73 import prior
from engine125 import (Frame,Service,need,key,parts,identity,wire_cut,DT,T,P,M,G,B,A,V,
                       proof,LEVEL,walk_atoms,limit_bound)
from research.navigation.s02.n94.long94 import RADIUS

ARMS=('v1','layered','full','residual','repick')


def xy(q):
    return type(q) is tuple and len(q)==2 and all(type(x) is int for x in q)


def points(rows):
    out=frozenset(rows)
    need(all(xy(q) for q in out),'integer world keys')
    return out


@dataclass(frozen=True,eq=False)
class Material:
    run_id:str
    i:int
    root:tuple
    end_ns:int
    low:tuple
    bounds:tuple
    center:tuple
    token:str
    parent:object
    zone:frozenset
    direct:frozenset
    unvisited:frozenset
    visited:frozenset
    veto:frozenset
    raw_veto:frozenset
    latched:frozenset
    risk:frozenset
    scorable:frozenset
    evaluated:frozenset
    scores:object
    ref:object
    phase='offline-D'
    origin=(0.,0.)

    def source(self,q):
        return A.source(q,self.veto,self.direct,self.zone,self.bounds)

    def read(self,k):
        pos=k[:2];center=A.centre(k)
        value=self.scores[pos][k[2]] if pos in self.evaluated else None
        tag=A.direction(k,front=self.source(pos),center=self.source(center),
            both=pos in self.zone and center in self.zone,risk=k in self.risk,
            scorable=pos in self.scorable,evaluated=pos in self.evaluated,score=value)
        return tag,value


def material(run_id,root,end_ns,low,direct,unvisited,visited,veto,risk,scorable,scores,previous=None):
    """Inputs are provided observations or explicitly synthetic facts, never live authorization."""
    root=tuple(root)
    need(type(run_id) is str and run_id and xy(low) and P.pose(root)
         and type(end_ns) is int and end_ns>=0,'material header')
    first=previous is None
    if not first:
        need(type(previous) is Material and previous.run_id==run_id and
             end_ns==previous.end_ns+DT,'parent version or clock')
    center=root[:2] if first else previous.center
    i=0 if first else previous.i+1
    parent=None if first else previous.token
    zone=prior.zone(center,low,(M.N,M.N))
    x,y=low
    bounds=(x,y,x+M.N-1,y+M.N-1)
    def inside(q):return x<=q[0]<x+M.N and y<=q[1]<y+M.N
    direct,unvisited,visited,veto,scorable=map(points,(direct,unvisited,visited,veto,scorable))
    need(all(inside(q) for q in direct) and unvisited<=direct and scorable<=direct,
         'direct/observed crop')
    raw_veto=frozenset(q for q in veto if inside(q))
    need(not direct&raw_veto,'same-page direct/veto collision')
    oldrisk=oldveto=frozenset()
    if not first:
        oldrisk=previous.risk;oldveto=previous.veto
        visited=visited|previous.visited
    veto=veto|oldveto
    latched=frozenset(q for q in veto if inside(q))
    need(not scorable&latched,'scorable veto')
    unvisited=unvisited-visited-latched
    scores={k:tuple(v) for k,v in scores.items()}
    evaluated=points(scores)
    need(evaluated<=scorable and all(len(v)==8 and all(type(z) is float and
         isfinite(z) and 0<=z<=1 for z in v) for v in scores.values()),'score domain')
    risk=frozenset(risk)|oldrisk|frozenset((*q,k,g) for q,v in scores.items()
            for k,z in enumerate(v) for g in (50,65) if z<g/100)
    A.closure(oldveto,oldrisk,veto,risk)
    token=key(('N125/1',run_id,i,root,end_ns,low,center,parent,
        *(sorted(z) for z in (direct,unvisited,visited,veto,raw_veto,risk,scorable)),sorted(scores.items())))
    return Material(run_id,i,root,end_ns,low,bounds,center,token,parent,zone,direct,
             unvisited,visited,veto,raw_veto,latched,risk,scorable,evaluated,MappingProxyType(scores),
             MappingProxyType(dict(version=i+1)))


@dataclass(frozen=True)
class Memo:
    arm:str
    primary:Service
    active:Service
    previous:dict
    bank:tuple
    digest:str


def memo_digest(arm,primary,active,r,bank):
    return key((arm,primary,active,identity(r),bank))


class Proposal:
    def __init__(self,frame,arm,primary,book,note):
        self.frame=frame;self.primary=primary;self.arm=arm;self.book=book
        self.note=note
        self.selected=book['selected']
        self._selection=self.selected
        self.status=book['status']
        self.issued=self.authorized=False

    def cut(self):
        r=self.selected
        need(r is not None and r is self._selection and self.book['selected'] is r,
             'no current selection')
        f=self.frame
        p,ns=f.cut(r)
        bank=f.next_bank if self.arm in ('v1','repick') else ()
        m=Memo(self.arm,self.primary,f.service,r,bank,memo_digest(
               self.arm,self.primary,f.service,r,bank))
        return p,ns,m


def previous_edges(row,grid):
    """Report the former chart under current gates, separately from the unpaid suffix."""
    ch=row['chart']
    if ch is None:return ()
    v=ch['entry'];out=[]
    for word in ch['words']:
        for u,c in walk_atoms(v,word):
            keys=G.key_readers(u,c)
            out.append((u,c,grid.category(u,c),grid.ok(u,c,LEVEL),keys))
        v=G.replay(v,word)[0]
    return tuple(out)


class Round:
    def __init__(self,d,*,pulse=lambda:None,cap=3000):
        need(type(d) is Material and LEVEL=='paid' and type(cap) is int and
             1<=cap<=3000,'offline material or cap')
        self.d=d;self.cap=cap;self.pulse=pulse
        pulse()
        self.grid=M.Masks(d)
        self.heads=G.vertices(self.grid,LEVEL)
        self._cache={}
        def distance(q):return hypot(q[0]*T.S-d.root[0],q[1]*T.S-d.root[1])
        self.probes=tuple(sorted((q for q in self.heads if q in d.unvisited and
                 q not in d.visited and d.source(q)=='direct' and distance(q)>RADIUS),
                 key=lambda q:(distance(q),q))[:8])
        self.stop=proof.literal(d,d.root,(),LEVEL)

    def accept(self,deadline_ns):
        need(self.probes,'empty discovery')
        q=self.probes[0];d=self.d
        return Service(d.run_id,key(('admit',d.token,q)),q,d.end_ns,deadline_ns)

    def offer(self,arm,deadline_ns,memo=None):
        need(arm in ARMS and type(deadline_ns) is int,'arm/clock')
        d=self.d
        old=None;primary=None;active=None
        note=dict(arm=arm,token=d.token,parent=d.parent,i=d.i,time=d.end_ns,
                  root=d.root,probes=self.probes,heads=tuple(self.heads.items()),
                  supported=self.stop['ok'],issued=False,authorized=False)
        def stop(reason,**extra):
            note.update(extra)
            return Proposal(None,arm,primary,dict(status=reason,rows=[],selected=None,
                ties=(),info={},issued=False,authorized=False),note)
        if memo is None:
            if not self.stop['ok']:return stop('root_stop_denied')
            if deadline_ns<=d.end_ns:return stop('deadline')
            if not self.probes:return stop('no_probe')
            primary=active=self.accept(deadline_ns)
        else:
            need(type(memo) is Memo and memo.arm==arm,'wrong arm')
            primary=memo.primary;active=memo.active;old=memo.previous
            link=old['frame']
            need(primary.deadline_ns==active.deadline_ns==deadline_ns and
                 primary.run_id==active.run_id==d.run_id and link[0]==active and
                 link[1]+1==d.i and link[2]==d.parent and link[3]+DT==d.end_ns and
                 old['status']=='verified' and old['eligible'] and old['goal']==active.goal
                 and old['t']['level']==LEVEL and old['audit']['passed'] and
                 old['audit']['first']['stop_verified'] and old['seal']==identity(old)
                 and wire_cut(old['t'])==d.root and memo.digest==memo_digest(
                 arm,primary,active,old,memo.bank),'different seam or stale quotation')
            note['old_edges']=previous_edges(old,self.grid)
            note['previous_m']=old['m']
        q=primary.goal[:2]
        note.update(primary=primary.goal,accepted=primary.service_id,listed=q in self.probes,
                    previous_target=active.goal,other_arrived=False,
                    direct=d.source(q),distance=hypot(q[0]*T.S-d.root[0],q[1]*T.S-d.root[1]),
                    excluded=q in d.visited)
        if not self.stop['ok']:return stop('root_stop_denied')
        if d.source(q)!='direct':return stop('goal_veto' if d.source(q)=='veto' else 'goal_unresolved')
        if P.hits(d.root,V.physical(primary.goal)):return stop('arrived')
        if arm=='repick' and active!=primary and P.hits(d.root,V.physical(active.goal)):
            note['other_arrived']=d.source(active.goal[:2])=='direct'
            note['other_source']=d.source(active.goal[:2])
        if d.end_ns>=deadline_ns:return stop('deadline')
        if arm=='repick' and old is not None:
            if not self.probes:return stop('empty_reselection')
            if self.probes[0]!=active.goal[:2]:active=self.accept(deadline_ns)
        note.update(target=active.goal,slot=active.service_id)
        # Same immutable input, method, price domain and old graph can share one run.
        method='v1' if arm=='repick' or (arm=='residual' and old is None) else arm
        bank=memo.bank if memo is not None and method=='v1' else ()
        index=(active,method,key(bank),old['seal'] if method=='residual' else None)
        if index not in self._cache:
            f=Frame(d,active,cap=self.cap,pulse=self.pulse,grid=self.grid,bank=bank)
            b=f.recheck(old) if method=='residual' else f.query(method)
            self._cache[index]=(f,b)
        f,b=self._cache[index]
        if b['selected'] is not None:
            need(b['selected']['goal']==active.goal and b['selected']['t']['level']==LEVEL,
                 'wrong service')
        note['method']=method
        note['cached_key']=key(index)
        return Proposal(f,arm,primary,b,note)
