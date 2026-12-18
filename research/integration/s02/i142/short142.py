"""I142/1. A single ordered mathematical inventory. Never a Page, owner or issuer.
Only the separately verified holder may link actual independent source references.
"""
from collections import deque
from dataclasses import dataclass, replace
from types import MappingProxyType
from typing import NamedTuple

T = 100_000_000
MATH = 'I142/offline-D/no-input-scores'
MODE = 'BV-native-world4cm-row-HT8/1'


def need(ok, why):
    if not ok:
        raise ValueError('I142: '+why)


@dataclass(frozen=True, eq=False)
class View:
    # Identity is the mathematical source object, never a T72 authority.
    m: object
    ref: object
    phase: str
    token: str
    parent: object
    origin = (0., 0.)
    kind = MATH

    @property
    def owner(self):
        return self.m

    @property
    def hit_sha256(self):
        return (MATH, 'no-physical-hit')

    def __getattr__(self, name):
        return getattr(self.m, name)




def view142(S, m):
    need(type(m) is S.Material and m.phase=='offline-D' and
         m.i==0 and m.end_ns==T and m.parent is None and m.center==(0.,0.) and
         m.low==(-120,-120) and m.root==(0.,0.,0.,0) and
         m.unvisited==m.direct-m.visited-m.veto and not m.evaluated and
         not m.scores and not m.risk and m.ref['version']==1 and
         m.zone==S.prior.zone(m.center,m.low,(241,241)), 'first no-score geometry only')
    # These tagged tuples cannot pass any digest validator. stream is a digest of
    # the numerical input ONLY for the original command checksum, not a P106 stream.
    ref=MappingProxyType(dict(mode=MATH,version=1,incoming=m.root[3],reference='front',
        material_token=m.token,decision_page=True,stream=S.key((MATH,'math-frame',m.token)),
        prefix_sha256=(MATH,'no-prefix'),source_digest=(MATH,'no-receipt'),
        owner_id=(MATH,'no-owner')))
    return View(m,ref,'material',m.token,None)


def three(C,S,R,d):
    # Compute the raw sequence including repeated readers. gather only returns
    # their first appearances. Use the same allowed-step gate and compare.
    from types import SimpleNamespace
    box=S.A.root_box(d)
    bare=S.A.root_box(d,raw=True)
    need(box['supported'],'root_stop_unsupported')
    queue=deque([(d.root,0)])
    layers=[[],[],[]]
    seen=set()
    count=0
    while queue:
        v,k=queue.popleft()
        if k>=3 or v in seen:
            continue
        seen.add(v)
        for _,cmd in R.initial(v):
            foot,keys=R.geometry(d.origin,v,cmd)
            count+=1
            if R.can_request(d,foot,keys):
                layers[k].extend(sorted(keys))
                queue.append((R.advance(v,cmd),k+1))
    v=SimpleNamespace(root=d.root,i=d.i,origin=d.origin,end_ns=d.end_ns,
        source=d.source,scorable=d.scorable,token=d.token,kind=d.kind,ref=d.ref,
        box=box,direct_box=bare)
    actual=R.gather(v,steps=3)
    groups=tuple(map(tuple,layers))
    order=C.order(groups,(),d.scorable,58081,False)
    need(count==actual['attempted'] and order==(actual['keys'],actual['windows'])
         and actual['issued'] is actual['authorized'] is False,'mandatory layer drift')
    return groups,actual


class Path(NamedTuple):
    position:int
    source_index:int
    route:str
    uid:str
    service:str
    count:int
    kind:str
    whole_ns:int
    packed_ns:int
    offer_ns:int
    cut:tuple
    nav_cut:tuple
    stop:frozenset
    body:frozenset
    readers:tuple


def coverage(B,book,index):
    rows=book['rows']
    expected=[]
    for j,r in enumerate(rows):
        need(r['source_index']==j and r['trace'] is not None,'source not traced')
        size=len(r['trace']['packets'])
        if size:
            expected.extend((j,n) for n in (size,*range(1,size)))
    need(len(expected)==len(index),'lost cut')
    for pos,((j,n),z) in enumerate(zip(expected,index,strict=True)):
        r=rows[j]
        full=n==len(r['trace']['packets'])
        tag='full' if full else ('packet_stop' if n==1 else 'prefix_stop')
        uid=r['route_id']+('' if full else ('.stop' if n==1 else '.stop.'+str(n)))
        need(type(z['occurrence']) is type(z['source_index']) is type(z['packet_count']) is int
             and z==dict(source_index=j,occurrence=pos,route_id=r['route_id'],uid=uid,
                          method=r['method'],service_id=r['service_id'],goal=r['goal'],
                          kind=tag,packet_count=n),'occurrence order or spelling')
    need(B.checked(book) is book,'not the original book')


def expand(C,S,G,B,book,pulse):
    coverage(B,book,book['index'])
    frozen=book['frozen']
    need(frozen['authorization'] is False and frozen['material_token']==book['scope']['material_token']
         and frozen['root']==book['scope']['root'],'bound material')
    paths=[]
    for p,(item,dep,who) in enumerate(zip(book['index'],frozen['routes'],
                                         frozen['identities'],strict=True)):
        j,n=item['source_index'],item['packet_count']
        r=book['rows'][j]; t=r['trace']; ps=t['packets']; pkt=ps[n-1]
        full=n==len(ps)
        if p%16==0:pulse()
        checks=t['checks'] if full else B._prefix(t,n)
        body,raw,foot=G._readers(C,S,checks,False)
        stop=frozenset(S.P.geometry((0.,0.),pkt['nav_cut'],(0.,0.))[0])
        ident=((r['route_id'],'paid',r['controls'],r['chart']) if full else
               (item['uid'],item['kind'],r['route_id'],ps[0]['parts'] if n==1 else n))
        need(who==ident and dep==(item['uid'],'paid',foot,tuple(dict.fromkeys(raw)))
             and stop<=body and any(x[0]=='root_stop' for x in checks)
             and any(x[0]=='wire_stop' and x[3]==T*n for x in checks)
             and pkt['end_ns']==n*T and t['paid_ns']==len(ps)*T and
             t['cost_ns']==sum(map(S.P.time_ns,t['controls'])) and
             t['paid_ns']==(t['cost_ns']+T-1)//T*T and
             all(S.P.hits(v,S.V.physical(r['goal'])) for v in
                 (t['end'],ps[-1]['cut'],ps[-1]['nav_cut'])),'route/cut price, stop or readers')
        paths.append(Path(p,j,r['route_id'],item['uid'],item['service_id'],n,
                 item['kind'],t['cost_ns'],t['paid_ns'],n*T,pkt['cut'],pkt['nav_cut'],
                 stop,body,raw))
    need(tuple(dict.fromkeys(k for z in paths for k in z.readers))==frozen['keys']
         and set(frozen['cells'])=={q for z in paths for q in z.body},'manifest union')
    return tuple(paths)


class Inventory:
    """One pre-score search. No late additions. A failed or partial pass is spent."""
    def __init__(self,C,S,G,R,B,m,*,pulse):
        need(S.V.Planner is B.Planner and B.trace is S.B.trace and
             S.P.geometry is R.geometry is S.B.geometry and S.T.S==.04 and
             S.P.READER_REVISION=='N100/1.world-closed' and S.T.OFF==C.OFF and
             B.TICK==S.DT==C.T==T and S.M.N==241,'geometry closure')
        d=view142(S,m)
        self.d=d; self.B=B; self.S=S; self.C=C
        self.mandatory,self.root_info=three(C,S,R,d)
        self.stop=frozenset(S.P.geometry(d.origin,d.root,(0.,0.))[0])
        calls=[]
        class V142(S.V.Planner):
            def _validate(nav,v):
                need(type(v) is View and v is d and v.owner is m and v.phase=='material'
                     and v.token==v.ref['material_token']==m.token and v.parent is None
                     and v.origin==(0.,0.) and v.ref['incoming']==v.root[3] and
                     v.ref['reference']=='front' and v.ref['decision_page'] is True
                     and not v.evaluated,'foreign numerical parent')
                return v
            def query(nav,goal,method='v1',budget=3000):
                j=len(calls)
                need(self.state=='collecting' and j<len(self.services) and
                     method=='v1' and type(budget) is int and budget==3000 and
                     S.V.goal4(goal)==S.V.goal4(self.services[j][1]),'extra query')
                pulse()
                begin=len(nav.quotes)
                answer=super().query(goal,method,budget)
                calls.append((self.services[j],begin,len(nav.quotes)))
                return answer
        nav=V142(level='paid')
        self.nav=nav
        self.update=nav.refresh(d)
        self.services=tuple(('s'+str(j),q) for j,q in enumerate(nav.probes(limit=8)))
        self.state='collecting'
        try:
            b=B._collect(nav,self.services,('v1',),3000)
        finally:
            self.state='spent'
        self.book=b; self.calls=tuple(calls)
        self.tape=nav.graph.trail
        need(b.owner is m and b['scope']['binding']==B._bind(d) and
             tuple(s for s,_,_ in calls)==self.services and
             self.tape.token==d.token and tuple(k for k,_ in self.tape.offers)==
             tuple(r['route_id'] for r in b['rows']) and
             len(nav.quotes)==len(b['rows']),'wandering search origin')
        for ((sid,xy),a,c),entry in zip(calls,b['ledger'],strict=True):
            need((a,c-a)==(entry['offset'],entry['count']) and 0<=entry['work']<=3000,
                 'query ledger')
            for j in range(a,c):
                z=b['rows'][j]; q=nav.quotes[j]
                need(z==dict(q,source_index=j,service_id=sid,uid=q['route_id'])
                     and z['trace'] is q['trace'] and z['goal']==S.V.goal4(xy),
                     'lost source identity')
        self.paths=None
        if b['complete']:
            self.paths=expand(C,S,G,B,b,pulse)
            self.state='frozen'
        else:
            need(b['frozen'] is None,'incomplete manifest')
    def demand(self,cap):
        need(self.state=='frozen' and self.paths is not None,'no complete inventory')
        self.B.checked(self.book)
        return self.C.order(self.mandatory,tuple(p.readers for p in self.paths),
                            self.d.scorable,cap,False)
    def dry(self):
        # B._adjudicate needs the publication phase tag. The tag is local to
        # its pure predicate. There is no actual publication, Page or credential.
        need(self.state=='frozen','dry comparison already consumed')
        self.state='spent'
        d=self.d
        dry=replace(d,phase='published',token=self.S.key((MATH,'unscored-test',d.token)))
        result=self.B._adjudicate(self.book,dry,3*T)
        need(result['issued'] is result['authorized'] is result['registered'] is False,
             'unexpected authority')
        return result


def match122(inv, material, order, *, anchor, originals):
    """Read-side join only after independent verification. No T122 imports/creation.
    The external record must name both the mathematical and the actual version.
    anchor = (source, real_token, math_token, original_enumeration, stream, cloud,
              transport_sha, intake121_rec, payment_ref).
    originals are ordered pairs (independent occurrence, Path). The solver
    cannot mint the occurrence or substitute its route id for the occurrence.
    """
    C=inv.C; d=inv.d; m=material
    need(type(m) is C.Material and type(m.binding) is tuple and len(m.binding)==16
         and type(anchor) is tuple and len(anchor)==9 and type(originals) is tuple
         and inv.state=='frozen','missing independent evidence')
    b=m.binding
    need(b[0][0]==MODE and b[0][2]==d.run_id==b[12].run and
         b[0][4]==b[12].session and b[1]==0 and b[14] is None and b[15]==b[12].pristine
         and b[6][:3]==(0,0,T) and b[8]==b[9]==(0.,0.,0.) and b[10]==0
         and m.root==d.root==(*b[9],b[10]) and m.low==d.low and
         m.direct==m.measured-m.veto==d.direct and m.visited==d.visited and
         m.unvisited==m.direct-m.visited==d.unvisited and m.veto==d.veto and
         m.scorable==m.direct&m.context==d.scorable and m.history==d.risk and
         m.prior==d.zone and m.token!=d.token, 'missing or substituted projection')
    for v in anchor:C.pin(v)
    need(anchor[:6]==(b[13],m.token,d.token,inv.book['enumeration_sha'],b[2],b[7])
         and anchor[7]==b[5] and order.source==b[13] and order.material==m.token
         and order.enumeration_sha==inv.book['enumeration_sha']
         and type(order.stop_body) is frozenset and order.stop_body==inv.stop and
         type(order.mandatory) is tuple and order.mandatory==inv.mandatory and
         type(order.paths) is tuple,'external order header')
    ids=set()
    for (identity,z),p,w in zip(originals,inv.paths,order.paths,strict=True):
        need(type(z) is Path and z==p and identity is not None and
             w.occurrence==identity and type(w.body) is frozenset and w.body==p.body and
             type(w.readers) is tuple and w.readers==p.readers,'source, price, stop or repetition')
        need(identity not in ids,'duplicate occurrence')
        ids.add(identity)
    return inv.demand(b[0][-2])
