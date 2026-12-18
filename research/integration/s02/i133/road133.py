"""I133/road. Offline D candidate only. No CLI, owner, hardware, receipts or permission.

Use only under a future, separately registered model. The driver never imports
the I132 experiment; the ray equations below use I132:106-160 with a new,
privately precommitted screen list. There is no route-to-target dictionary.
"""
from copy import deepcopy
from hashlib import sha256
from importlib.util import spec_from_file_location
from pathlib import Path
from types import SimpleNamespace
from fractions import Fraction
from math import sin, cos, floor, hypot, radians
from time import process_time_ns
import json
import sys

T = 100_000_000
BASE = (0., 0., 0., 0)
LOW = (-120, -120)
BOUNDS = (-120, -120, 120, 120)
RIG = 'fec8ed9b6ea299ed4f4ccf0f1f2f32b96d3b6563583f1d6917c9d5a5bb7a5a92'


def need(ok, why):
    if not ok:
        raise ValueError(why)


def digest(v):
    return sha256(repr(v).encode('ascii')).hexdigest()


def bind133():
    """Once in a fresh, authorized foreground. Pin canonical sources, never patch old files."""
    W = Path(__file__).resolve().parents[4]
    here = Path(__file__).resolve().parent
    need(here == W/'research/integration/s02/i133', 'wrong source root')
    manifest = here.parent/'i132/INPUTS.sha256'
    need(sha256(manifest.read_bytes()).hexdigest() ==
         'dc81d5d2c6f98c580aa4ef5c99a9cdaa6db8d7a9f437bc08f465866bf98adc64','pin set')
    expected = {W/p:h for h,p in (line.split('  ',1) for line in manifest.read_text().splitlines())}
    nav = W/'research/navigation/s02'
    ns = 'research.navigation.s02.'
    pins = {ns+'n82.motion':nav/'n100/canonical/n82/motion.py',
            'research.integration.s02.i102.run102':here.parent/'i116/canonical/i102/run102.py'}
    for k in ('nav95','graph95','trail102'):
        pins[ns+'n95.'+k] = nav/('n102/canonical/n95/'+k+'.py')
    for p in pins.values():
        need(sha256(p.read_bytes()).hexdigest()==expected[p], 'canonical source drift')
    need(not set(pins).intersection(sys.modules), 'dirty canonical imports')

    class Pinned:
        def find_spec(self, fullname, path=None, target=None):
            if fullname in pins:
                return spec_from_file_location(fullname, pins[fullname])

    binder = Pinned()
    sys.meta_path.insert(0,binder)
    try:
        from research.navigation.s02.n82 import motion as P
        from research.navigation.s02.n84 import access as A
        from research.navigation.s02.n85 import masks as M
        from research.navigation.s02.n92 import contract92 as C
        from research.navigation.s02.n95 import graph95 as G, nav95 as V
        from research.leader.s02.c73 import prior
        from research.integration.s02.i89 import forecast89 as F
        from research.integration.s02.i116 import contract116 as K
        from research.integration.s02.i97.fork97 import _packet
        from research.sim.s02.p56.port56 import wire_parts
        from research.strategy.s02.e91 import policy as E
    finally:
        sys.meta_path.remove(binder)
    for k,p in pins.items():
        need(Path(sys.modules[k].__file__).resolve()==p, 'unrecognized module '+k)
    for module in (P,A,M,C,G,V,prior,F,K,K.R,K.R.ident,E,sys.modules[_packet.__module__],
                   sys.modules[wire_parts.__module__]):
        p=Path(module.__file__).resolve()
        need(sha256(p.read_bytes()).hexdigest()==expected[p], 'source pin '+p.name)
    need(P.READER_REVISION=='N100/1.world-closed' and V.search is G.search
         and C.geometry is M.geometry is P.geometry and K.R.T==F.T==P.TICK==T, 'wrong semantics')
    return SimpleNamespace(P=P,A=A,M=M,C=C,G=G,V=V,F=F,R=K.R,prior=prior,
                           wire=wire_parts,profile=lambda p:_packet(p['effective'])[1])


def rays133(rig_bytes):
    """P91 original active indices. Never takes a field frame or recorded points."""
    need(type(rig_bytes) is bytes and sha256(rig_bytes).hexdigest()==RIG, 'public calibration')
    rig=json.loads(rig_bytes)
    angles=rig['decoder']; mask=bytes.fromhex(rig['active_mask_le_hex'])
    need(len(mask)==7200 and sum(z.bit_count() for z in mask)==48845, 'active slots')
    samples={(r,c) for r in range(0,1800,18) for c in (23,25,27,29,31)}
    samples.add((1779,23))
    rays=[]
    for r,c in sorted(samples):
        b=32*r+c
        if not mask[b//8] & (1<<(b%8)):
            continue
        a=radians(r*.2+floor(1.73*c/55.56*20)*.01+.13)
        h=a+radians(angles['horizontal_clockwise_deg'][c])
        v=radians(angles['vertical_deg'][c])
        t=round(((r+1.73*c/55.56)/1800/10)*1.e9)
        need(t==round((r+Fraction(c*173,5556))*T/1800) and 0<=t<T, 'slot time')
        o=(.1725+.03498*cos(a),-.03498*sin(a))
        d=-(.84849-.005843221999999981)/sin(v)
        need(.2<=d<=15, 'beam range')
        p=o[0]+d*cos(v)*cos(h),o[1]-d*cos(v)*sin(h)
        rays.append((t,b,o,p,d))
    return tuple(sorted(rays))


def _place(local,pose):
    x,y=local; X,Y,a=pose
    return X+(x*cos(a)-y*sin(a)),Y+(x*sin(a)+y*cos(a))


def _hit(o,p,screens):
    best=None
    for i,j,y in screens:
        lo,hi=0.,1.
        for u,v,a,b in ((o[0],p[0],(i-.5)*.04,(j+.5)*.04),
                         (o[1],p[1],(y-.5)*.04,(y+.5)*.04)):
            if u==v:
                if u<a or u>b:lo=2.
            else:
                l,r=(a-u)/(v-u),(b-u)/(v-u)
                lo=max(lo,min(l,r));hi=min(hi,max(l,r))
        if lo<=hi:
            x=o[0]+lo*(p[0]-o[0])
            item=(lo,(max(i,min(j,floor(x/.04+.5))),y))
            if best is None or item<best:best=item
    return best


def _observe(F,p,rays,screens):
    # Only the selected, rechecked current packet reaches this function.
    ground={};veto={};near=outside=0
    for t,b,o,z,d in rays:
        at=F.at(p['start'],p['effective'],t)
        a,g=_place(o,at),_place(z,at)
        cut=_hit(a,g,screens)
        if cut is not None:
            if d*cut[0]<.2:near+=1
            else:veto.setdefault(cut[1],(b,t))
            continue
        q=F.key(*g)
        if max(map(abs,q))>120:
            outside+=1
            continue
        ground.setdefault(q,(t,b,q,at,a,g))
    need(not set(ground)&set(veto), 'screen/direct conflict')
    return tuple(ground.values()),tuple(sorted(veto.items())),near,outside


class _Geometry:
    """Static D ingredients consumed by Masks and entry_menu. Never an N84 Page."""
    phase='I133_analytic_prior_only'
    low=LOW
    origin=(0.,0.)
    bounds=BOUNDS
    risk=scorable=evaluated=frozenset()

    def __init__(self,b,arm,i,old,packet,observation,poses):
        self.b=b
        self.i=i
        self.run_id=arm
        self.root=packet['cut']
        self.end_ns=(i+1)*T
        self.parent=old.token if old else None
        self.ref={'version':i+1}
        self.zone=old.zone if old else b.prior.zone((0.,0.),LOW,(241,241))
        self.basis,blocking,near,outside=observation
        ground=frozenset(v[2] for v in self.basis)
        prev=old.direct if old else frozenset()
        veto=old.latched if old else frozenset()
        self.direct=prev|ground
        self.latched=veto|frozenset(dict(blocking))
        need(not self.latched&self.direct, 'inconsistent model history')
        self.visited=frozenset(q for q in self.direct if any(
            hypot(.04*q[0]-r[0],.04*q[1]-r[1])<=b.V.RADIUS for r in poses))
        self.unvisited=self.direct-self.visited
        self.new=ground-prev
        self.delta=dict(ground=tuple(sorted(ground)),new=tuple(sorted(self.new)),
                        latched=blocking,near=near,outside=outside,basis=self.basis)
        self.token=digest(('D-model-only',arm,self.parent,i,packet['start'],packet['effective'],
                           self.root,self.delta))

    def source(self,q):
        return self.b.A.source(q,self.latched,self.direct,self.zone,self.bounds)

    def read(self,key):
        a,c=key[:2],self.b.A.centre(key)
        return self.b.A.direction(key,front=self.source(a),center=self.source(c),
               both=a in self.zone and c in self.zone,risk=False,scorable=False,
               evaluated=False,score=None),None


def _view(d):
    F=d.b.F
    class View:
        # Do not invent the frame, selected-source arrays or authentication of a native View.
        witnesses=F.View.witnesses
        events=F.View.events
    v=View()
    v.basis=d.basis;v.cache={}
    v.direct=v.seen=d.direct
    v.veto=d.latched
    v.unknown=frozenset((x,y) for x in range(-120,121) for y in range(-120,121)
                        if (x,y) not in d.direct and (x,y) not in d.latched)
    return v

def _residual(b,d,t,a,end):
    """Reprice a pre-existing wire interval. Never rebuild a 40 ms primitive from a 100 ms cut.

    All remaining nominal atoms (including any cut atom) and all their chart
    readers are conservatively checked on the current map. A standalone first
    stop of a fresh route also has the exact N92 first-stop rule below.
    """
    need(0<=a<end<=len(t['packets']), 'empty or clipped interval')
    route=tuple(dict(p,end_ns=(k+1)*T) for k,p in enumerate(t['packets'][a:end]))
    need(b.R.ident.state(route[0]['start'])==b.R.ident.state(d.root), 'wrong residual root')
    need(b.R._trace(d.root,route)==route[-1]['cut'], 'wire end')
    lo,hi=a*T,end*T
    checks=[]
    if a:
        body,keys=b.P.geometry(d.origin,d.root,(0.,0.))
        checks.append(('root_stop',-1,0,None,tuple(sorted(body)),tuple(sorted(keys))))
    for kind,j,r,u,xy,keys in t['checks']:
        if u is not None:
            if lo<u<=hi:checks.append((kind,j,r,u-lo,xy,keys))
        elif kind in ('entry_stop','root_stop'):
            if a==0:checks.append((kind,j,r,None,xy,keys))
        else:
            need(kind in ('atom','atom_stop'), 'unknown reader class')
            p=t['primitives'][r]
            if p['start_ns']<hi and p['end_ns']>lo:checks.append((kind,j,r,None,xy,keys))
    need(any(x[0]=='wire_stop' and x[3]==hi-lo for x in checks), 'missing stop')
    audit=b.C.assess(dict(level='paid',packets=route,checks=checks),d.source,d.read)
    need(audit['first'] and (not audit['passed'] or audit['first']['stop_verified']), 'stop drift')
    return route,audit,tuple(checks)


def _options(b,d,graph,grid,nav,limit,cap,remaining,carry):
    # Never use ground-truth screens in the planner, including in target selection.
    def distance(q):return hypot(.04*q[0]-d.root[0],.04*q[1]-d.root[1])
    goals=sorted((q for q in graph.probes if q in d.unvisited and
                 d.source(q)=='direct' and distance(q)>b.V.RADIUS),key=lambda q:(distance(q),q))
    views=_view(d)
    offers=[];log=[];runs=[];sources={}
    def take(t,goal,start,end,kind,source,standalone=False):
        if t['route_id'] not in sources:
            sources[t['route_id']]=dict(goal=goal,source=source,chart=t['chart'],
                controls=t['controls'],packets=t['packets'],original_root=t['root'],
                material=t['token'],cost_ns=t['cost_ns'],paid_ns=t['paid_ns'])
        route,audit,checks=_residual(b,d,t,start,end)
        if standalone:
            need(start==0 and end==1,'wrong first cut')
            # N92.first reads all effective and requested subpieces + stops, not the unused nominal tail.
            checks=tuple(v for v in checks if b.C._first_check(v[0],v[3]))
            audit=b.C.assess(dict(level='paid',checks=checks,packets=route),d.source,d.read)
        ok=audit['passed'] and audit['first']['stop_verified']
        name=b.V.classify(audit['failures'])
        row=dict(id=len(log),route_id=t['route_id'],parent=t['token'],version=d.token,
                 goal=goal,kind=kind,source=source,start=start,end=end,
                 terminal=(end==len(t['packets'])),end_pose=route[-1]['cut'],
                 service_pose=t['end_state'],nominal_full_ns=t['cost_ns'],
                 wire_ns=len(route)*T,pad_ns=route[-1]['pad_ns'],status=name,
                 fits=len(route)<=remaining,prior=len(audit['prior']),
                 failures=audit['failures'],checks_sha=digest(checks))
        log.append(row)
        if ok and row['fits']:
            row['index']=len(offers)
            offers.append(dict(meta=row,t=t,packets=route,events=views.events(route),
                               first_only=standalone))
        return audit
    carry_ix=None
    if carry is not None:
        t,goal,a,end=carry
        n=len(offers)
        take(t,goal,a,end,'continuation','old_wire_rechecked')
        if len(offers)>n:carry_ix=n
        for z in range(a+1,min(end,a+remaining+1)):
            take(t,goal,a,z,'old_prefix','old_wire_rechecked')
    for g in goals[:limit]:
        goal=b.V.goal4(g)
        # G.search itself uses N85.entry_menu on d.root. No clamping to chart=nearest.
        answer,rec=b.G.search(d,grid,graph,goal,'paid',nav,cap)
        need(rec['work']<=cap,'search cost')
        runs.append(dict(goal=goal,status=rec['status'],work=rec['work'],pops=rec['pops'],
                  hybrid_pops=rec['hybrid_pops'],joins=rec.get('join'),blocks=rec['blocks'],
                  local=len(rec['connections']),returned=answer is not None))
        trials=[('connection',chart) for chart in rec['connections']]
        if answer is not None:trials.append(('answer',answer))
        for j,(kind,ch) in enumerate(trials):
            seq=b.V.controls(ch)
            rid=digest((d.token,nav,goal,j,kind,seq,ch))
            graph.trail.offer(rid,ch)
            try:
                need(seq,'zero-length goal')
                t=b.C.trace(d.token,rid,'paid',d.root,seq,**ch)
                need(b.P.hits(t['end'],b.V.physical(goal)) and
                     b.G.accepts(t['end_state'],goal), 'wrong endpoint')
                need(not (t['issued'] or t['authorized']), 'no permissions in D')
            except ValueError as exc:
                log.append(dict(id=len(log),goal=goal,source=kind,route_id=rid,
                                status='unresolved',reason=str(exc),chart=ch))
                continue
            n=len(t['packets'])
            # Retain full quote even if it costs more than the remaining time.
            whole=take(t,goal,0,n,'route',kind)
            if n>1:
                first=take(t,goal,0,1,'packet_stop',kind,True)
                need(first['passed']==whole['first']['stop_verified'],'first cut disagreement')
            for k in range(2,min(n,remaining+1)):
                take(t,goal,0,k,'prefix',kind)
            if not whole['passed'] and nav=='v1':
                # As in N95._deny, suspend this representation, not every route to the goal.
                bad={x[2] for x in whole['failures']}
                for idx,_,_,u,_,word in t['segments']:
                    if idx>=0 and idx in bad and word in graph.live.get(u,{}):
                        graph.reject(u,word,(rid,b.V.classify(whole['failures'])))
    request=b.R._project(offers,tuple(sorted(b.F.identity(q) for q in d.direct)),remaining*T,True)
    # complete applies to this listed finite menu, never to all paths or all arrival poses.
    book=dict(sources=sources,targets=goals,deferred=goals[limit:],queries=runs,terms=log,
              feedback=tuple(graph.feedback),trail_count=len(graph.trail.events),
              trail_sha=digest(graph.trail.events),links=tuple(graph.trail.offers),
              all_paths_enumerated=False,menu=request)
    return offers,book,carry_ix


def _choose(b,d,offers,book,carry_ix,rule):
    raw=b.R.offline(book['menu'],method='B4' if rule=='hold' else rule)
    ties=raw['choice']['ties']
    def order(j):
        q=offers[j]['packets']
        return b.profile(q[0]),len(q),j
    k=min(ties,key=order,default=None)
    hold=rule=='hold' and carry_ix is not None
    if hold:k=carry_ix
    book.update(scores=raw,hold=hold,old_remaining_index=carry_ix,
                heads=sorted({book['menu']['words'][j]['word'][0] for j in ties}),
                selected=k,representative_override=raw['choice']['id']!=k)
    if k is None:
        if offers:book['stop']='no_predicted_service'
        elif not book['targets']:book['stop']='no_measured_vertex'
        elif any(r['status']=='budget' for r in book['queries']):book['stop']='budget_unresolved'
        else:book['stop']='no_certified_offer'
        return None,None
    offer=offers[k];r=offer['meta'];t=offer['t']
    need(r['version']==d.token and r['fits'], 'stale decision')
    route,audit,checks=_residual(b,d,t,r['start'],r['end'])
    if offer['first_only']:
        checks=tuple(z for z in checks if b.C._first_check(z[0],z[3]))
        audit=b.C.assess(dict(level='paid',checks=checks,packets=route),d.source,d.read)
    need(audit['passed'] and audit['first']['stop_verified'] and
         route==offer['packets'] and digest(checks)==r['checks_sha'],'changed quote or stop')
    p=route[0]
    need(b.R.ident.motion(p['effective'])==book['menu']['words'][k]['word'][0], 'first packet drift')
    book['first']=p
    book['predicted_first']=tuple(key for dt,key in offer['events'] if dt==T)
    book['selected_literal']=(t['controls'],t['chart'],tuple(q['effective'] for q in route))
    nxt=(t,r['goal'],r['start']+1,r['end']) if len(route)>1 else None
    return p,nxt

def _sweep(b,p):
    # Model-side stop check. Runs only after selection, never to filter the menu.
    x=p['start']
    cells=set()
    for raw,eff in zip(p['parts'],p['effective'],strict=True):
        for a in (raw,eff):
            cells.update(b.P.geometry((0.,0.),x,a[1:])[0])
        _,ds,da=eff
        x=(x[0]+ds*cos(x[2]),x[1]+ds*sin(x[2]),x[2]+da,
           1 if ds>0 else -1 if ds<0 else x[3])
        cells.update(b.P.geometry((0.,0.),x,(0.,0.))[0])
    need(b.R.ident.state(x)==b.R.ident.state(p['cut']),'model integration drift')
    return cells


def run133(b,*,model_id,rig_bytes,screens,steps,nav,rule,sites,cap):
    """Yield one private audit row per same-arm decision, including terminal or rejection.

    model_id, layout, beam version, denominator, caps, rule and stop conditions
    must first be registered independently. No interactive action input or other arm.
    """
    need(type(model_id) is str and model_id.strip(), 'new model identity required')
    need(nav in ('v1','layered','full') and rule in ('hold','B4','cumulative','rate'), 'comparison')
    need(type(screens) is tuple and all(type(r) is tuple and len(r)==3 and
         all(type(z) is int and abs(z)<=120 for z in r) and r[0]<=r[1] for r in screens),
         'static screen geometry')
    need(all(type(i) is int for i in (steps,sites,cap)) and
         1<=steps<=2400 and 1<=sites<=128 and 1<=cap<=50000, 'bounded experiment')
    rays=rays133(rig_bytes)
    obstacles={(x,y) for left,right,y in screens for x in range(left,right+1)}
    arm=digest(('I133:D',model_id,nav,rule,steps,sites,cap))
    graph=b.G.Graph()
    raw=((T,0.,0.),)
    p=dict(start=BASE,cut=BASE,parts=raw,effective=b.wire(raw),end_ns=T,pad_ns=0)
    old=carry=None
    poses=[]
    previous_grid=None
    expected=()
    for i in range(steps+1):
        need(p['start']==(BASE if old is None else old.root) and
             p['end_ns']==T and b.R._trace(p['start'],(p,))==p['cut'], 'foreign branch')
        # Nothing from the next packet enters the present selection.
        log=dict(domain='D_analytic_only',arm=arm,i=i,elapsed_ns=(i+1)*T,
                 remaining_ns=(steps-i)*T,previous_model_packet=p,issued=False,authorized=False)
        conflict=sorted(_sweep(b,p)&obstacles)
        if conflict:
            yield dict(log,stop='model_sweep_intersection',conflict=conflict)
            return
        obs=_observe(b.F,p,rays,screens)
        poses.append(p['cut'])
        d=_Geometry(b,arm,i,old,p,obs,poses)
        measured={b.F.identity(q) for q in d.new}
        log.update(version=d.token,previous=d.parent,root=d.root,observed=d.delta,
                   new_after_initial=len(measured) if i else 0,
                   predicted_and_new=sorted(measured.intersection(expected)) if i else [],
                   missed=sorted(measured.difference(expected)) if i else [],
                   unmet=sorted(set(expected)-measured))
        if i==steps:
            yield dict(log,stop='deadline_settlement_only')
            return
        stop=b.A.root_box(d)
        if not stop['supported']:
            yield dict(log,stop='root_unverified',root_audit=stop)
            return
        tic=process_time_ns()
        grid=b.M.Masks(d)
        # refresh calls the original vertices(grid, level) and invalidates old live permissions.
        update=graph.refresh(d,grid,'paid')
        if previous_grid is not None:
            update['world_delta']=b.V.reconcile(previous_grid,grid)
        previous_grid=grid
        if nav=='v1':graph.launch(grid,'paid')
        prepared=process_time_ns()
        offers,book,ix=_options(b,d,graph,grid,nav,sites,cap,steps-i,carry)
        quoted=process_time_ns()
        pkt,carry=_choose(b,d,offers,book,ix,rule)
        selected=process_time_ns()
        log.update(graph_update=update,decision=book,prices_cpu_ns=(
                   prepared-tic,quoted-prepared,selected-quoted))
        if pkt is None:
            yield dict(log,stop=book['stop'])
            return
        # Never issue an order. Keep a detached packet in the analytic model, close old permissions.
        old=d
        p=dict(pkt)
        expected=book['predicted_first']
        del offers,grid
        yield deepcopy(log)

