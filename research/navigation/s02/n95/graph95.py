"""N95 directed macro graph. No I/O, no authorizations. All costs are integer ns."""
from collections import Counter,defaultdict
from heapq import heappop,heappush
from math import hypot,atan2,pi
from ..n71.connect import quick, hybrid
from ..n84.motion import T,next_state,time_ns,angle,need
from ..n85.masks import tile,template,positions,SIDE,Masks
from ..n85.proof import entry_menu
from ..n85.transfer import accepts
from ..n85.search import path
from .trail102 import Trail,Walk

INF=10**30
def replay(u,w):
    dt=0
    for c in w:
        dt+=T.ns(u[2],c);u=next_state(u,c)
    return u,dt

def vertices(grid,level):
    """One unvisited representative per active world tile; also all stop headings there."""
    table=grid.tables[level]
    live=0
    for h in range(16):
        live|=table[h,'S'] & (table[h,'F'] | table[h,'R'] | table[h,'+'] | table[h,'-'])
    rows={}
    for xy in positions(grid.low,live&grid.unvisited):
        a,b=tile(xy)
        key=((xy[0]-a*SIDE-10)**2+(xy[1]-b*SIDE-10)**2,xy)
        if (a,b) not in rows or key<rows[a,b]:rows[a,b]=key
    return {p:tuple(h for h in range(16) if grid.ok((*p,h),'S',level)) for _,p in rows.values()}

def key_readers(u,c):
    i,j,h=u[:3]
    return tuple((i+x,j+y,k,z) for x,y,k,z in template(h,c)[1])

class Layer:
    """N71 geometric adapter, using N85 absolute masks, never C60 plate data."""
    def __init__(self,d,grid,level,avoid=None):
        self.d=d;self.grid=grid;self.level=level;self.map=self
        self.avoid=avoid
        self.reasons=Counter();self.block={};self.lookups=0
    def world(self,v):return v[0]*T.S,v[1]*T.S,T.TH[v[2]]
    def ok(self,u,c):
        self.lookups+=1
        if self.avoid is not None and any(k[:3]==self.avoid for k in key_readers(u,c)):
            self.reasons['counterfactual']+=1
            self.block.setdefault('counterfactual',(u,c,self.avoid))
            return False
        if self.grid.ok(u,c,self.level):return True
        reason=self.grid.category(u,c)
        self.reasons[reason]+=1
        if reason not in self.block:self.block[reason]=(u,c,key_readers(u,c))
        return False
    def why(self,u,c):
        ks=key_readers(u,c)
        if self.avoid is not None and any(k[:3]==self.avoid for k in ks):return 'counterfactual',ks
        return self.grid.category(u,c),ks
    def risk(self,u,c):
        z=[]
        for key in key_readers(u,c):
            tag,val=self.d.read(key)
            if tag=='input_pass':z.append(val-key[-1]/100)
            else:
                need(tag=='prior_direction' or (tag=='unresolved' and self.level in ('pending','possible')),
                     'mask/read mismatch')
                z.append(0.)  # no margin credit for unevaluated keys
        return min(z,default=0.)

def inspect(grid,u,w,level):
    for idx,c in enumerate(w):
        if not grid.ok(u,c,level):
            return (idx,u,c,grid.category(u,c),key_readers(u,c))
        u=next_state(u,c)
    return None

class Graph:
    def __init__(self):
        self.bank={};self.live=defaultdict(dict);self.probes={};self.history={}
        self.feedback=[];self.suspended=set()
        self.trail=None;self.branch=None;self.writers={}
    def child102(self):
        g=Graph()
        g.trail=self.trail
        g.branch=self.trail.emit('temporary',self.branch)
        return g
    def refresh(self,d,g,level):
        self.live=defaultdict(dict);self.suspended=set();self.feedback=[]
        self.probes=vertices(g,level)
        self.trail=Trail(d,self.probes,level)
        self.branch=0
        self.history.update({p:(d.token,hs) for p,hs in self.probes.items()})
        cnt=Counter();changes=[]
        for (u,w),(v,dt,old,origin) in tuple(self.bank.items()):
            bad=inspect(g,u,w,level)
            active=bad is None
            stage=('kept' if old else 'reopened') if active else ('withdrawn' if old else 'dormant')
            if active:self.live[u][w]=(v,dt)
            if active:
                # Old spelling, fresh current template admission. Never credit a
                # local call on this page unless it actually writes again.
                self.writers[u,w]=self.trail.origin(self.trail.emit(
                    'renew',self.branch,u,w,v,dt,origin,stage,self.writers.get((u,w))))
            self.bank[u,w]=(v,dt,active,origin)
            cnt[stage]+=1
            if active!=old:changes.append((stage,u,w,v,bad))
        return dict(counts=dict(cnt),changes=tuple(changes),probes=len(self.probes),
                    seen_sites=len(self.history),current_edges=sum(map(len,self.live.values())),
                    old_quotes_valid=False)
    def add(self,u,w,origin,*,writer102=None):
        if not w or (u,w) in self.suspended:return
        v,dt=replay(u,w)
        if u==v:return
        prev=self.writers.get((u,w)) if w in self.live.get(u,{}) else None
        self.writers[u,w]=self.trail.origin(self.trail.emit(
            'write',self.branch,u,w,v,dt,origin,writer102,prev))
        self.bank[u,w]=(v,dt,True,origin)
        self.live[u][w]=(v,dt)
        return v,dt
    def reject(self,u,w,reason):
        self.trail.emit('suspend',self.branch,u,w,self.writers.get((u,w)),reason)
        self.suspended.add((u,w))
        self.live[u].pop(w,None)
        if (u,w) in self.bank:
            v,dt,_,tag=self.bank[u,w];self.bank[u,w]=(v,dt,False,tag)
        self.feedback.append((u,w,reason))
    def launch(self,g,level):
        """Map-only directed ray skeleton. Both gear writes and local parking pivots."""
        for xy,heads in self.probes.items():
            for h in heads:
                for c in T.CMDS:
                    u=(*xy,h,1)
                    if not g.ok(u,c,level):continue
                    v=next_state(u,c);w=c
                    if c in 'FR':
                        while tile(v)==tile(u) and v[:2] not in self.probes and len(w)<SIDE and g.ok(v,c,level):
                            if any(g.ok(v,k,level)!=g.ok(u,k,level) for k in '+-'):break
                            v=next_state(v,c);w+=c
                    for gear in (-1,1):self.add((*xy,h,gear),w,'terrain')
    def extend(self,L,u,t,*,writer102=None):
        # Insert the actual target and approach breaks before jumping across a tile.
        for c in T.CMDS:
            if not L.ok(u,c):continue
            v=next_state(u,c);w=c
            if c in 'FR':
                while (v[:2]!=t[:2] and tile(v)==tile(u) and v[:2] not in self.probes
                       and len(w)<SIDE and L.ok(v,c)):
                    if any(L.grid.ok(v,k,L.level)!=L.grid.ok(u,k,L.level) for k in '+-'):break
                    if v[0]==t[0] and u[0]!=t[0] or v[1]==t[1] and u[1]!=t[1]:break
                    v=next_state(v,c);w+=c
            self.add(u,w,'extension',writer102=writer102)
        return tuple(self.live[u].items())

def local(L,G,u,t,remaining,rec,walk):
    """Quick one/two-ray cluster, then bounded continuous SE(2) hybrid search.
    Free endpoint bearing is a proposal, never a restriction on global successors.
    """
    b=atan2(t[1]-u[1],t[0]-u[0])
    opts=[t[2]] if t[2] is not None else list(dict.fromkeys(
        min(range(16),key=lambda h:abs(angle(T.TH[h]-y))) for y in (b,b+pi)))
    successes=[]
    for h in opts:
        dst=(*t[:2],h,t[3])
        walk.emit('call',walk.pop,'cluster',dst,None)
        got,r=quick(L,u,dst,elbows=True)
        source=walk.trial('cluster',dst,got,r)
        rec['clusters'].append((u,dst,r))
        if got:
            w=''.join(got[1])
            if w and G.add(u,w,'cluster',writer102=source):successes.append(w)
    if successes or not remaining:return 0
    spent=0
    for h in opts:
        dst=(*t[:2],h,t[3])
        if spent>=remaining:break
        walk.emit('call',walk.pop,'hybrid',dst,min(remaining-spent,384))
        got,r=hybrid(L,u,dst,cap=min(remaining-spent,384))
        source=walk.trial('hybrid',dst,got,r)
        r['word']=''.join(got[1]) if got else None
        rec['hybrid'].append((u,dst,r));spent+=r['pops']
        if got:
            w=''.join(got[1])
            if w and G.add(u,w,'hybrid',writer102=source):break
    return spent

def search(d,g,G,t,level,method,cap,avoid=None):
    """All methods use identical paid entries and N39 physical actions.
    Only the full method asserts exhaustion of this finite lattice.
    """
    cold=method=='full'
    walk=Walk(G,t,level,method,cap,avoid)
    if cold:g=Masks(d)
    L=Layer(d,g,level,avoid)
    rec=dict(method=method,pops=0,hybrid_pops=0,clusters=[],hybrid=[],reused=0,cold=cold,
             connections=[],pop_limit=cap,avoid=avoid)
    def done(status,found=None):
        walk.done(status,rec)
        rec.update(status=status,attempted_edges=L.lookups,blocks=dict(L.reasons),
                   examples=L.block,work=rec['pops']+rec['hybrid_pops'])
        return found,rec
    if cap==0:return done('budget')
    entries,join=entry_menu(d,g,level);rec['join']=join
    if avoid is not None:
        from ..n84.motion import advance,geometry
        def safe(lead):
            s=d.root
            for a in lead:
                if any(k[:3]==avoid for k in geometry(d.origin,s,a)[1]):return False
                s=advance(s,a)
            return True
        entries={k:v for k,v in entries.items() if safe(v)}
    if not entries:return done('unknown' if join['failures'] else 'out_of_scope')
    def lower(u):
        if cold:return 0
        return int(39999998*hypot(u[0]-t[0],u[1]-t[1]))
    q=[];dist={};parents={};launched=set()
    for u,lead in entries.items():
        n=sum(map(time_ns,lead));dist[u]=n;parents[u]=None
        walk.seed(u,lead,n)
        heappush(q,(n+lower(u),n,u))
    while q:
        _,n,u=heappop(q)
        if n!=dist.get(u):continue
        left=cap-rec['pops']-rec['hybrid_pops']
        if left<=0:return done('budget')
        rec['pops']+=1
        goal=accepts(u,t)
        walk.expand(u,n,goal)
        if goal:
            s,words=path(parents,u)
            row=dict(entry=s,lead=tuple(entries[s]),words=words)
            walk.capture(row,u)
            return done('found',row)
        if method=='v1':
            before=set(G.live.get(u,()))
            # No reference solution or goal-conditioned old path is the trigger.
            if (len(launched)<2 and tile(u) not in launched and
                    max(abs(u[j]-t[j]) for j in (0,1))<=2*SIDE):
                launched.add(tile(u))
                rec['hybrid_pops']+=local(L,G,u,t,min(max(0,left-1)//2,384),rec,walk)
                # Commit the actual paid lineage before any other relaxation can
                # replace a parent. Only this call's terminal proposals qualify.
                a,prefix=path(parents,u)
                for w,(v,price) in G.live.get(u,{}).items():
                    if accepts(v,t) and G.bank[u,w][3] in ('cluster','hybrid'):
                        rec['connections'].append(dict(entry=a,lead=tuple(entries[a]),words=prefix+(w,)))
                        walk.capture(rec['connections'][-1],u,G.writers[u,w])

            succ=G.extend(L,u,t,writer102=walk.pop)
            rec['reused']+=len(before)
        else:
            succ=[]
            for c in T.CMDS:
                if method=='traditional' and c in 'FR' and u[2]%2:continue
                if L.ok(u,c):succ.append((c,(next_state(u,c),T.ns(u[2],c))))
        walk.emit('expand',walk.pop,len(succ))
        for w,(v,dt) in succ:
            edge=G.writers[u,w] if method=='v1' else None
            walk.consider(u,w,v,dt,n+dt,dist.get(v),edge)
            if n+dt>=dist.get(v,INF):continue
            parents[v]=(u,w);dist[v]=n+dt
            heappush(q,(n+dt+lower(v),n+dt,v))
    if set(L.reasons)&{'unpaid','prior_unpaid','missing','outside'}:return done('unknown')
    return done('no_path' if cold else 'exhausted_restricted')
