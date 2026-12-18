"""BS N95. No authority. Geometry proposals and static audits only."""
from math import hypot
from collections import Counter
from .graph95 import Graph,search,replay
from ..n84.access import Page,sha,wire
from ..n84.motion import need,T,TICK,pose,hits,time_ns,direct,chart_atoms,next_state
from ..n84.chain import packet_digest
from ..n85.masks import Masks
from ..n85.network import state
from ..n85.revision import reconcile
from ..n92.contract92 import trace,assess,_hash
from ..n94.long94 import RADIUS

METHODS=('v1','full','layered','traditional','direct')
def snapshot(page):
    """A borrowed current page, not a new Page or permission. No registration by fields."""
    need(type(page) is Page and page.valid(page.token,page.end_ns),'current T82/N84 Page')
    need(page.phase in ('material','published') and page.ref['incoming']==page.root[3]
         and page.ref['reference']=='front' and page.origin==(0.,0.)
         and page.i in (0,1,2) and page.end_ns==(page.i+1)*TICK
         and page.ref['decision_page'] is (page.i<2) and sha(page.ref['material_token'])
         and ((page.phase=='material')==(page.token==page.ref['material_token']))
         and (page.phase!='material' or not page.evaluated),'page binding')
    return page


def goal4(t):
    need(type(t) in (list,tuple) and len(t) in (2,4),'service format')
    return state(tuple(t)+(None,None) if len(t)==2 else t,True)
def physical(t):
    return (t[0]*T.S,t[1]*T.S,None if t[2] is None else T.TH[t[2]],t[3])

def classify(failures):
    if not failures:return 'verified'
    if any(tag in ('veto','latched_low','input_low') for f in failures for _,tag in f[-1]):
        return 'rejected'
    return 'unknown'

def controls(chart):
    seq=list(chart['lead']);u=chart['entry']
    for w in chart['words']:
        seq.extend(chart_atoms(u,w));u=replay(u,w)[0]
    return tuple(seq)

def lineage(chart,recs):
    """Use actual segment origin and word, not price equality or a nearby pose."""
    if not chart:return ()
    u=chart['entry'];out=[]
    for w in chart['words']:
        v,dt=replay(u,w)
        actual=tuple((z,a,b) for r in recs for z in ('clusters','hybrid') for a,b,i in r[z]
                     if a==u and i.get('word')==w and v[:3]==b[:3] and b[3] in (None,v[3]))
        out.append((u,v,w,dt,actual));u=v
    return tuple(out)

def replay_row(d,t):
    audit=assess(t,d.source,d.read)
    if audit['first']:
        first=audit['first']
        first.update(token=d.token,route_id=t['route_id'],start_ns=d.end_ns,
                     end_ns=d.end_ns+TICK,command_sha256=packet_digest(
                         d.ref['stream'],d.run_id,d.i+1,first['parts']))
    return audit

def checked_row(d,level,goal,method,rid,seq,chart):
    base=dict(token=d.token,root=d.root,goal=goal,method=method,route_id=rid,
              controls=seq,chart=chart,level=level,paid_ns=None,first=None,trace=None,
              issued=False,authorized=False,registered=False,analysis_only=True)
    try:
        price=sum(map(time_ns,seq));base['cost_ns']=price
        if len(seq)>128 or price>128*TICK or any(abs(a)>16 for a,b in seq):
            return dict(base,status='out_of_scope',reason='wire_trace_bound')
        t=trace(d.token,rid,level,d.root,seq,**chart)
        need(hits(t['end'],physical(goal)),'wrong service endpoint')
        audit=replay_row(d,t)
    except ValueError as exc:
        return dict(base,status='unknown',reason=str(exc),cost_ns=base.get('cost_ns'))
    status=classify(audit['failures'])
    return dict(base,status=status,trace=t,end=t['end'],first=audit['first'],
                paid_ns=t['paid_ns'],audit=audit,packets=t['packets'],primitives=t['primitives'],
                fits_bs1=d.end_ns+t['paid_ns']<=3*TICK,
                all_best_first_identified=False)

def status_of(rows,recs):
    if any(r['status']=='verified' for r in rows):return 'verified'
    stages={r['status'] for r in recs}
    if 'budget' in stages:return 'budget'
    if 'unknown' in stages or any(r['status']=='unknown' for r in rows):return 'unknown'
    if 'no_path' in stages:return 'no_path'
    if rows and all(r['status']=='rejected' for r in rows):return 'rejected'
    return 'out_of_scope'

class Planner:
    _validate=staticmethod(snapshot)
    def __init__(self,level='paid'):
        need(level in ('strict','paid'),'qualification')
        self.level=level;self.graph=Graph();self.d=None;self.grid=None
        self.seen=set();self.visited=set();self.quotes=[];self.seq=0
        self._retired=set();self._seals={};self._poison=False
    def refresh(self,page):
        d=self._validate(page);old=self.d
        need(not self._poison and d.token not in self._retired and sha(d.token) and pose(d.root),'stale page')
        same=False
        if old is not None:
            same=d.i==old.i
            need(d.run_id==old.run_id and (type(d) is type(old)) and d.token!=old.token,'cross-run/replay')
            if same:
                need(old.phase=='material' and d.phase=='published' and d.ref['material_token']==old.token
                     and d.root==old.root and old.low==d.low and old.ref['stream']==d.ref['stream']
                     and old.end_ns==d.end_ns and old.parent==d.parent
                     and not old.evaluated and old.risk<=d.risk
                     and all(getattr(old,k)==getattr(d,k) for k in
                             ('direct','unvisited','visited','zone','latched','scorable')),
                     'publication drift')
            else:
                need(d.i==old.i+1 and d.parent==old.token and old.phase=='published'
                     and d.end_ns==old.end_ns+TICK and old.risk<=d.risk
                     and d.ref['prior_stream']==old.ref['stream'],'missing parent/history')
        self._poison=True
        before=self.grid;self.grid=Masks(d);self.d=d
        self.active_level=(('pending' if self.level=='strict' else 'possible')
                           if d.phase=='material' else self.level)
        self.seen.update(d.direct);self.visited.update(d.visited)
        self.quotes=[];self._seals={};self.seq=0
        upd=self.graph.refresh(d,self.grid,self.active_level)
        if d.i<2:self.graph.launch(self.grid,self.active_level)
        else:self.graph.live.clear()
        if old is not None:
            self._retired.add(old.token)
            if not same:upd['world_delta']=reconcile(before,self.grid)
        self._validate(d);self._poison=False
        return dict(upd,token=d.token,root=d.root,phase=d.phase,terminal=d.i==2,
                    direct_seen=len(self.seen),visited=len(self.visited),archived_edges=len(self.graph.bank),
                    active_edges=sum(map(len,self.graph.live.values())),authorized=False,issued=False)
    def current(self):
        need(self.d is not None and not self._poison and self.d.i<2,'terminal/inactive')
        return self._validate(self.d)
    def probes(self,limit=8):
        d=self.current()
        need(type(limit) is int and 0<=limit<=128,'bounded probe count')
        def distance(q):return hypot(q[0]*T.S-d.root[0],q[1]*T.S-d.root[1])
        return tuple(sorted((q for q in self.graph.probes if q in d.unvisited and
                        q not in self.visited and d.source(q)=='direct' and distance(q)>RADIUS),
                        key=lambda q:(distance(q),q))[:limit])
    def _deny(self,r):
        # Reject only the segment actually used. A cut depends on the paid lineage;
        # rejecting this representation is conservative, not a universal physical cut.
        if not r.get('trace') or not r['audit']['failures'] or not r['chart']:return
        bad={f[2] for f in r['audit']['failures']}
        for j,_,_,u,_,w in r['trace']['segments']:
            if j>=0 and j in bad:self.graph.reject(u,w,(r['route_id'],r['status']))
    def query(self,goal,method='v1',budget=3000):
        d=self.current();t=goal4(goal)
        need(method in METHODS and type(budget) is int and 0<=budget<=50000,'search contract')
        rows=[];recs=[];remaining=budget;self.seq+=1
        def offer(seq,chart,kind):
            rid=_hash(('n95/1',d.token,d.root,t,self.level,self.seq,method,kind,len(rows),seq,chart))
            r=checked_row(d,self.level,t,method,rid,seq,chart)
            r['source']=kind
            r['links']=lineage(chart,recs)
            r['hybrid_triggered']=any(s['hybrid'] for s in recs)
            r['hybrid_word_used']=any(z=='hybrid' for *_,matches in r['links'] for z,a,b in matches)
            if r['trace'] and d.phase=='material':
                r['material_only']=True
            rows.append(r)
            self.graph.trail.offer(rid,chart)
            self._seals[rid]=_hash((r['token'],r['root'],r['goal'],method,self.level,seq,chart))
            return r
        if method=='direct':
            for seq in direct(d.root,physical(t)):
                offer(tuple(seq),{},'analytic')
        else:
            # A bounded V1 miss or a failed literal never masquerades as disconnection.
            modes=('v1','full') if method=='v1' else (method,)
            for mode in modes:
                allot=(remaining*2//3 if mode=='v1' else remaining)
                answer,rec=search(d,self.grid,self.graph,t,self.active_level,mode,allot)
                recs.append(rec);remaining-=rec['work']
                for alternate in rec['connections']:
                    if alternate==answer:continue
                    if any(row['chart']==alternate for row in rows):continue
                    r=offer(controls(alternate),alternate,'local_connection')
                    if r.get('audit') and r['audit']['failures'] and any(
                         tag!='unresolved' for f in r['audit']['failures'] for q,tag in f[-1]):
                        self._deny(r)
                if answer is None:continue
                r=offer(controls(answer),answer,mode if mode==method else 'cold_fallback')
                if r['status']=='verified':break
                # Pending material needs an authentic measurement; don't change its label.
                if d.phase=='material' and r.get('audit') and all(
                    tag=='unresolved' for f in r['audit']['failures'] for q,tag in f[-1]):break
                if mode=='v1':self._deny(r)
        if method=='v1' and d.phase=='material' and rows and remaining:
            main=next((r for r in rows if r['source']=='v1' and r.get('trace')),None)
            if main is not None:
                unpaid=tuple(dict.fromkeys(k[:3] for k in main['trace']['demand']['keys']
                            if k[3]==50 and d.read(k)[0]=='unresolved'))
                if unpaid:
                    avoid=unpaid[len(unpaid)//2]
                    # Private graph, no published facts and no inherited live edge bypass.
                    tmp=self.graph.child102()
                    alt,rec=search(d,self.grid,tmp,t,self.active_level,'v1',remaining,avoid)
                    recs.append(rec);remaining-=rec['work']
                    for a in ([alt] if alt else [])+rec['connections']:
                        if any(r['chart']==a for r in rows):continue
                        backup=offer(controls(a),a,'blind_replacement')
                        backup['avoided']=avoid
                        if backup['trace']:
                            backup['avoid_confirmed']=not any(k[:3]==avoid for k in backup['trace']['demand']['keys'])
                            if backup['avoid_confirmed']:
                                u=a['entry']
                                for j,w in enumerate(a['words']):
                                    self.graph.add(u,w,'blind_replacement',
                                        writer102=(self.graph.trail.offers[-1],j))
                                    u=replay(u,w)[0]
        self.current()
        self.quotes.extend(rows)
        diag=dict(search=tuple(recs),sources=tuple((r['route_id'],r['source'],r['status']) for r in rows),
                  spent=budget-remaining,feedback=tuple(self.graph.feedback),phase=d.phase,
                  all_optimal_words=False)
        good=[r for r in rows if r['status']=='verified']
        if good:return dict(min(good,key=lambda x:(x['cost_ns'],x['route_id'])),diagnostic=diag)
        if rows:
            best=min(rows,key=lambda x:(x['status']!='unknown',x['cost_ns'] or INF_PRICE,x['route_id']))
            return dict(best,status=status_of(rows,recs),diagnostic=diag)
        return dict(status=status_of(rows,recs),root=d.root,goal=t,method=method,token=d.token,
                    diagnostic=diag,trace=None,controls=(),route_id=None,cost_ns=None,paid_ns=None,
                    first=None,issued=False,authorized=False)
    def verify(self,r):
        d=self.current()
        need(r['token']==d.token and r['root']==d.root and r['level']==self.level and
             self._seals.get(r['route_id'])==_hash((d.token,d.root,r['goal'],r['method'],self.level,
                 r['controls'],r['chart'])),'stale or substituted quote')
        check=checked_row(d,self.level,r['goal'],r['method'],r['route_id'],r['controls'],r['chart'])
        need(all(check.get(k)==r.get(k) for k in ('trace','first','cost_ns','paid_ns','end')),
             'quote replay mismatch')
        self.current()
        return check
    def requests(self):
        d=self.current();k={};routes=[]
        for r in self.quotes:
            if r['trace']:
                t=r['trace'];k.update(dict.fromkeys(t['demand']['keys']));routes.append(t['t78'])
        return dict(token=d.token,root=d.root,keys=tuple(k),routes=tuple(routes),
                    windows=tuple(dict.fromkeys(q[:2] for q in k)),authorized=False,issued=False)

INF_PRICE=10**30
