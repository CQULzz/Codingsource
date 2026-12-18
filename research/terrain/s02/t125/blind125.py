"""T125/1. Score-blind request wire. No device, serving, sensor or issuer imports.
The mathematical side receives the pinned I142 closure by injection, in its own domain.
"""
from hashlib import sha256
from types import MappingProxyType
from typing import NamedTuple
import json

T = 100_000_000


def need(ok, reason):
    if not ok:
        raise ValueError("T125 " + reason)


def wire(obj):
    return json.dumps(obj, sort_keys=True, ensure_ascii=True, allow_nan=False,
                      separators=(',', ':')).encode('ascii')


def pin(data):
    return sha256(wire(data)).hexdigest()


def ordered(points):
    return tuple(sorted(points))


class Blind125(NamedTuple):
    # These are math fields only. 'previous' is the prior blind wire hash.
    run: str
    i: int
    previous: object
    root: tuple
    end_ns: int
    low: tuple
    direct: tuple
    unvisited: tuple
    visited: tuple
    veto: tuple
    history: tuple
    scorable: tuple


class Source125(NamedTuple):
    index: int
    service: str
    route: str
    goal: tuple
    origin: str
    status: str
    controls: tuple
    chart: str                  # exact canonical JSON, no opaque Python object
    cost_ns: int
    paid_ns: int
    end: tuple
    end_state: object
    packets: tuple              # entries below
    checks: tuple               # kind, piece, subpiece, until, full body, ordered keys
    trace_sha: str              # I142 repr convention, not custody evidence


class Packet125(NamedTuple):
    start: tuple
    cut: tuple
    nav_start: tuple
    nav_cut: tuple
    end_ns: int
    pad_ns: int
    parts: tuple
    effective: tuple


class Cut125(NamedTuple):
    position: int
    source_index: int
    route: str
    uid: str
    service: str
    count: int
    kind: str
    whole_ns: int
    packed_ns: int
    offer_ns: int
    cut: tuple
    nav_cut: tuple
    stop: tuple
    body: tuple
    readers: tuple


class Inventory125(NamedTuple):
    blind_sha: str
    math_token: str
    math_parent: object
    enumeration_sha: str
    stop: tuple
    mandatory: tuple
    services: tuple             # ((id,goal), first_row, one_past_last, work)
    rows: tuple
    paths: tuple
    keys: tuple
    windows: tuple


def _tuples(x):
    if type(x) is list:
        return tuple(map(_tuples,x))
    need(type(x) in (int,float,str,bool,type(None)), 'unexpected structured value')
    return x


def decode125(data, *, inventory):
    """Decode only typed mathematical literals, never a grant or a live object.
    Transport must bind the original bytes, direction and size before decoding.
    """
    need(type(data) is bytes and type(inventory) is bool,'wire type')
    raw=_tuples(json.loads(data.decode('ascii')))
    if inventory:
        b=Inventory125(*raw)
        rows=[]
        for row in b.rows:
            r=Source125(*row)
            rows.append(r._replace(packets=tuple(Packet125(*z) for z in r.packets)))
        value=b._replace(rows=tuple(rows),paths=tuple(Cut125(*z) for z in b.paths))
    else:
        value=Blind125(*raw)
    need(wire(value)==data,'noncanonical transfer')
    return value


def math_identity(blind,center,parent):
    # Exactly N125.service125.material + engine125.key, no evaluated XY.
    # Keep signed zero, original root types and the *first* center.
    x,y=blind.low
    within=tuple(q for q in blind.veto if x<=q[0]<x+241 and y<=q[1]<y+241)
    args=('N125/1',blind.run,blind.i,blind.root,blind.end_ns,blind.low,center,parent,
          *(sorted(z) for z in (blind.direct,blind.unvisited,blind.visited,blind.veto,
                                within,blind.history,blind.scorable)),[])
    return sha256(repr(args).encode('utf8')).hexdigest()


def encode(C, S, B, I, blind, d, stop, layers, services, calls, b, paths):
    need(paths is not None and b['complete'] is True and B.checked(b) is b and
         b.owner is d.owner and b['scope']['binding'] == B._bind(d), 'unsealed input')
    I.coverage(B, b, b['index'])
    spans = []
    for service, (who, left, right), item in zip(services, calls, b['ledger'], strict=True):
        need(service == who and left == item['offset'] and right-left == item['count']
             and 0 <= item['work'] <= 3000, 'ledger')
        spans.append((service, left, right, item['work']))
    rows = []
    for j, r in enumerate(b['rows']):
        t = r['trace']
        need(t is not None and t['token'] == d.token == r['token'] and t['root'] == d.root
             and t['level'] == 'paid' and t['issued'] is t['authorized'] is False
             and r['source_index'] == j and t['packets'] == r['packets'] and
             (t['cost_ns'],t['paid_ns']) == (r['cost_ns'], r['paid_ns']), 'source')
        raw = tuple(Packet125(*(x[k] for k in Packet125._fields)) for x in t['packets'])
        checks = tuple((name,a,c,u,tuple(body),tuple(keys))
                       for name,a,c,u,body,keys in t['checks'])
        rows.append(Source125(j,r['service_id'],r['route_id'],r['goal'],wire(r['source']).decode('ascii'),
                    r['status'],tuple(r['controls']),wire(r['chart']).decode('ascii'),
                    t['cost_ns'],t['paid_ns'],t['end'],t['end_state'],raw,checks,
                    sha256(repr(t).encode()).hexdigest()))
    cuts = tuple(Cut125(*x[:12],ordered(x.stop),ordered(x.body),x.readers) for x in paths)
    keys,wins = C.order(layers,tuple(x.readers for x in cuts),d.scorable,58081,False)
    result = Inventory125(pin(blind),d.token,d.parent,b['enumeration_sha'],ordered(stop),
                          layers,tuple(spans),tuple(rows),cuts,keys,wins)
    need(result.math_token==math_identity(blind,d.center,result.math_parent),
         'foreign numerical parent')
    wire(result)
    return result


def second(C,S,G,R,B,I,m,pulse):
    """Page one only. Independent fresh planner, NOT another first scan or a live Page."""
    need(m.i == 1 and m.parent is not None and m.ref['version']==2 and
         m.phase=='offline-D' and m.end_ns==2*T and m.center==(0.,0.) and
         not m.evaluated and not m.scores and m.zone==S.prior.zone(m.center,m.low,(241,241))
         and m.unvisited==m.direct-m.visited-m.veto,'page one')
    ref=MappingProxyType(dict(mode=I.MATH,version=2,incoming=m.root[3],reference='front',
        material_token=m.token,decision_page=True,stream=S.key((I.MATH,'math-frame',m.token)),
        prefix_sha256=(I.MATH,'no-prefix'),source_digest=(I.MATH,'no-receipt'),
        owner_id=(I.MATH,'no-owner')))
    d=I.View(m,ref,'material',m.token,m.parent)
    mandatory, _=I.three(C,S,R,d)
    stop=frozenset(S.P.geometry(d.origin,d.root,(0.,0.))[0])
    calls=[]
    collecting=False
    class Second(S.V.Planner):
        def _validate(nav,v):
            need(v is d and type(v) is I.View and v.owner is m and v.phase=='material' and
                 v.ref is ref and v.token==v.ref['material_token']==m.token and
                 v.parent==m.parent and v.origin==(0.,0.) and v.ref['incoming']==v.root[3]
                 and v.ref['reference']=='front' and v.ref['decision_page'] is True
                 and not v.evaluated,'changed view')
            return v
        def query(nav,goal,method='v1',budget=3000):
            j=len(calls)
            need(collecting and j<len(services) and method=='v1' and type(budget) is int
                 and budget==3000 and S.V.goal4(goal)==S.V.goal4(services[j][1]),'query')
            pulse()
            a=len(nav.quotes)
            result=super().query(goal,method,budget)
            calls.append((services[j],a,len(nav.quotes)))
            return result
    nav=Second(level='paid')
    nav.refresh(d)
    services=tuple(('s'+str(j),q) for j,q in enumerate(nav.probes(limit=8)))
    collecting=True
    try:
        b=B._collect(nav,services,('v1',),3000)
    finally:
        collecting=False
    need(nav.current() is d and b.owner is m and b['scope']['binding']==B._bind(d)
         and b['complete'] and nav.graph.trail.token==d.token and
         tuple(k for k,_ in nav.graph.trail.offers)==tuple(r['route_id'] for r in b['rows'])
         and len(nav.quotes)==len(b['rows']) and tuple(x[0] for x in calls)==services,
         'incomplete original page one')
    for (sid,xy),a,c in calls:
        for j in range(a,c):
            q=nav.quotes[j]; z=b['rows'][j]
            need(z==dict(q,source_index=j,service_id=sid,uid=q['route_id'])
                 and z['trace'] is q['trace'] and z['goal']==S.V.goal4(xy),'source order')
    paths=I.expand(C,S,G,B,b,pulse)
    return d,stop,mandatory,services,tuple(calls),b,paths,nav


class Enumerator125:
    """Keep the two math parents in this interpreter only. No scores, permissions or dry run."""
    def __init__(self,C,S,G,R,B,I,*,pulse):
        need(S.V.Planner is B.Planner and B.trace is S.B.trace and
             S.P.geometry is R.geometry is S.B.geometry and S.T.S==.04 and
             S.P.READER_REVISION=='N100/1.world-closed' and S.T.OFF==C.OFF and
             B.TICK==S.DT==C.T==I.T==T and S.M.N==241 and callable(pulse),'closure')
        self.modules=C,S,G,R,B,I
        self.pulse=pulse
        self.i=0
        self.parent=self.previous=None
        self.owners=[]

    def collect(self, offer):
        i,self.i=self.i,-1
        C,S,G,R,B,I=self.modules
        need(type(offer) is Blind125 and type(offer.i) is int and i==offer.i in (0,1)
             and offer.end_ns==(i+1)*T and offer.previous==self.previous,'out of order')
        for layer in offer[6:]:
            need(type(layer) is tuple and ordered(frozenset(layer))==layer,'not canonical')
        for q in offer.history:C.centre(q)
        self.pulse()
        m=S.material(offer.run,offer.root,offer.end_ns,offer.low,*offer[6:],{},
                     previous=self.parent)
        need(wire((m.i,m.root,m.low,*(ordered(z) for z in
             (m.direct,m.unvisited,m.visited,m.veto,m.risk,m.scorable))))==
             wire((i,offer.root,offer.low,*offer[6:])) and not m.scores and
             not m.evaluated and m.center==(0.,0.),'math projection drift')
        if not i:
            inv=I.Inventory(C,S,G,R,B,m,pulse=self.pulse)
            need(inv.state=='frozen','incomplete original first page')
            args=(inv.d,inv.stop,inv.mandatory,inv.services,inv.calls,inv.book,inv.paths)
            owner=inv
        else:
            *args,owner=second(C,S,G,R,B,I,m,self.pulse)
        result=encode(C,S,B,I,offer,*args)
        self.pulse()
        self.owners.append((owner,args[-2],result))
        self.parent=m
        self.previous=result.blind_sha
        self.i=i+1
        return result
