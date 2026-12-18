"""N125/1. Static, single-service, no execution authority or external I/O."""
from dataclasses import dataclass
from math import ceil, floor, hypot, isqrt, remainder, tau, dist
from types import FunctionType
from hashlib import sha256
from research.navigation.s02.n82 import motion as P
from research.navigation.s02.n84 import access as A
from research.navigation.s02.n85 import masks as M, proof
from research.navigation.s02.n92 import contract92 as B
from research.navigation.s02.n95 import graph95 as G, nav95 as V

T=P.T
DT=P.TICK
LEVEL='paid'
METHODS=('v1','layered','full')


def need(ok,msg):
    if not ok:raise ValueError('N125: '+msg)


def key(x):
    return sha256(repr(x).encode('utf8')).hexdigest()


def parts(p):
    return tuple((k,float(x).hex(),float(a).hex()) for k,x,a in p)


def chart(v,lead,word=''):
    return dict(entry=v,lead=tuple(lead),words=(word,) if word else ())


@dataclass(frozen=True)
class Service:
    run_id:str
    service_id:str
    goal:tuple
    start_ns:int
    deadline_ns:int

    def __post_init__(self):
        need(type(self.run_id) is str and self.run_id and type(self.service_id) is str
             and self.service_id and type(self.start_ns) is type(self.deadline_ns) is int
             and 0<=self.start_ns<self.deadline_ns and
             (self.deadline_ns-self.start_ns)%DT==0,'service')
        object.__setattr__(self,'goal',V.goal4(self.goal))


def first_centre(root,low):
    """Only observed position, yaw, incoming sign, chart spacing and domain."""
    x,y,a,g=root
    if g not in (-1,1):return None,'no_incoming_motion'
    br=[h for h,b in enumerate(T.TH) if abs(remainder(a-b,tau))<=1e-10]
    if len(br)!=1:return None,'not_chart_heading'
    h=br[0]
    step=tuple(g*z for z in T.V[h])
    t=(x/T.S,y/T.S)
    k=0 if abs(step[0])>=abs(step[1]) else 1
    j=1-k
    s=1 if step[k]>0 else -1
    first=(floor(t[k]) if s>0 else ceil(t[k]))+s
    skipped=[]
    for n in range(M.N):
        b=first+s*n
        if not low[k]<=b<low[k]+M.N:break
        c=round(t[j]+(b-t[k])*step[j]/step[k])
        if not low[j]<=c<low[j]+M.N:break
        i,l=(b,c) if k==0 else (c,b)
        v=(i,l,h,g)
        cmd=(g*hypot(i*T.S-x,l*T.S-y),0.)
        if not P.hits(P.advance(root,cmd),proof.metric(v)):continue
        try:P.time_ns(cmd)
        except ValueError:
            skipped.append((v,cmd));continue
        return (v,(cmd,)),('skipped_zero_ns',tuple(skipped)) if skipped else None
    return None,('no_positive_ray_centre',tuple(skipped))


def pivot_options(root):
    """No translation, no gear write and no assignment of a chart pose to the root."""
    x,y,a,g=root
    i,j=round(x/T.S),round(y/T.S)
    if not P.hits(root,(i*T.S,j*T.S,a,g)):return (),('not_at_centre',)
    out=[];why=[]
    for s in (1,-1):
        h=min(range(16),key=lambda h:(s*(T.TH[h]-a))%tau)
        w=remainder(T.TH[h]-a,tau)
        if not w:
            why.append(('aligned_no_paid_pivot',h));continue
        cmd=(0.,w)
        try:P.time_ns(cmd)
        except ValueError:
            why.append(('pivot_unrepresentable',h,w));continue
        v=(i,j,h,g)
        if s*w<=0 or not P.hits(P.advance(root,cmd),proof.metric(v)):
            why.append(('unmatched_pivot',h));continue
        out.append((v,(cmd,)))
    return tuple(out),tuple(why)


def limit_bound(u,t):
    d=isqrt(((u[0]-t[0])**2+(u[1]-t[1])**2)*39999998**2)
    if t[2] is None:return d
    costs=[]
    for c in '+-':
        h=u[2];n=0
        for _ in range(16):
            if h==t[2]:break
            n+=T.ns(h,c)
            h=(h+(1 if c=='+' else -1))%16
        costs.append(n)
    return d+min(costs)


def wire_cut(t):
    """Verify the relative clock and actual first-block increments separately."""
    p=t['packets'][0]
    root=t['root']
    need(p['start']==p['nav_start']==root and p['end_ns']==DT,'cut root/time')
    actual=raw=root
    ds=da=0.;prev=0
    need(len(p['parts'])==len(p['effective'])>0,'wire length')
    from math import cos,sin
    for (k,x,a),(j,v,w) in zip(p['parts'],p['effective']):
        nx,na=ds+x,da+a
        need(prev<j==k<=DT and parts(((j,nx-ds,na-da),))==parts(((k,v,w),)),
             'wire cumulative cancellation')
        X,Y,b,g=raw
        raw=(X+v*cos(b),Y+v*sin(b),b+w,1 if v>0 else -1 if v<0 else g)
        actual=P.advance(actual,(v,w))
        ds,da,prev=nx,na,k
    need(prev==DT and actual==p['nav_cut'] and raw==p['cut']
         and P.hits(actual,raw),'actual endpoint')
    return actual


def remainder_chart(t):
    """Expire the first paid block. Any part cut through a lattice atom becomes a lead."""
    old=t['chart']
    seq=t['controls']
    k=0
    while k<len(seq) and t['primitives'][k]['end_ns']<=DT:k+=1
    need(k<len(seq),'no unpaid motion')
    atom=t['primitives'][k]
    partial=atom['start_ns']<DT
    delta=()
    if partial:
        d,w=seq[k]
        for until,ed,ew in t['packets'][0]['effective']:
            if until>atom['start_ns']:d-=ed;w-=ew
        delta=((d,w),)
        need(P.time_ns(delta[0])==atom['end_ns']-DT,'fragment ns changed')
    n=k+int(partial)
    tail=delta+seq[n:]
    if old['entry'] is None:return tail,None
    sizes=len(old['lead'])
    if n<sizes:
        v=old['entry'];lead=delta+old['lead'][n:];word=''.join(old['words'])
    else:
        atoms=''.join(old['words'])
        v=G.replay(old['entry'],atoms[:n-sizes])[0]
        lead=delta;word=atoms[n-sizes:]
    ch=chart(v,lead,word)
    need(V.controls(ch)==tail,'residual spelling')
    return tail,ch


def identity(row):
    t=row['t']
    return key((row['frame'],row['goal'],row['id'],row['price'],row['m'],
                row['status'],row['eligible'],row['cut'],row['controls'],row['chart'],
                t['token'],t['root'],t['route_id'],t['level'],t['cost_ns'],t['paid_ns'],
                t['controls'],t['chart'],t['primitives'],t['packets'],t['end'],t['end_state'],
                row['audit']['first'],row['audit']['failures'],row['audit']['passed']))


class Frame:
    """Use once per immutable material/root/time. Never reads the next version."""
    def __init__(self,d,service,*,cap=3000,pulse=lambda:None,grid=None,bank=()):
        need(P.READER_REVISION=='N100/1.world-closed' and
             P.geometry is M.geometry is B.geometry and G.T is T and
             G.entry_menu is proof.entry_menu and T.S==.04 and DT==100000000,
             'wrong canonical sources')
        need(type(service) is Service and d.run_id==service.run_id and
             type(d.i) is int and d.i>=0 and A.sha(d.token) and
             type(d.end_ns) is int and service.start_ns<=d.end_ns<=service.deadline_ns
             and (d.end_ns-service.start_ns)%DT==0 and d.origin==(0.,0.)
             and P.pose(d.root) and type(d.root) is tuple and
             type(cap) is int and 1<=cap<=3000,'frame/contract')
        self.d=d;self.service=service;self.now=d.end_ns;self.token=d.token
        self.root=d.root;self.target=service.goal;self.cap=cap;self.pulse=pulse
        self.budget=(service.deadline_ns-self.now)//DT
        self.binding=(service,d.i,d.token,self.now,d.root)
        self.material=(d.phase,d.parent,d.low,d.origin,d.ref['version'])
        self.grid=M.Masks(d) if grid is None else grid
        need(self.grid.token==d.token and self.grid.version==d.ref['version'],'grid mismatch')
        self.bank=bank
        self.next_bank=()
        self._menus={};self._seal={};self._books={}
        self._serial=0

    def current(self):
        d=self.d
        need((self.service,d.i,d.token,d.end_ns,d.root)==self.binding and
             (d.phase,d.parent,d.low,d.origin,d.ref['version'])==self.material and
             self.grid.token==d.token and self.service.run_id==d.run_id,'stale frame')
        self.pulse()

    def arrived(self):
        self.current()
        if not P.hits(self.root,V.physical(self.target)):return False
        return proof.literal(self.d,self.root,(),LEVEL)['ok']

    def _route(self,label,ch=None,seq=None,*,target=None):
        self.current()
        need((ch is None)!=(seq is None),'one spelling')
        goal=self.target if target is None else target
        self._serial+=1
        rid=label+'/'+str(self._serial)
        seq=V.controls(ch) if ch is not None else tuple(seq)
        row=dict(id=rid,frame=self.binding,goal=goal,controls=seq,chart=ch,
                 status='unresolved',reason=None,price=None,m=None,issued=False,
                 authorized=False,eligible=False)
        if not seq:
            row['reason']='zero_action';return row
        try:
            price=sum(P.time_ns(a) for a in seq)
            row.update(price=price,m=(price+DT-1)//DT)
            if len(seq)>128 or price>128*DT:
                row['reason']='trace_limit';return row
            if ch is not None:
                bad=G.inspect(self.grid,ch['entry'],''.join(ch['words']),LEVEL)
                row['template_failure']=bad
            t=B.trace(self.token,rid,LEVEL,self.root,seq,**(ch or {}))
            ev=B.assess(t,self.d.source,self.d.read)
        except ValueError as exc:
            row['reason']='literal: '+str(exc);return row
        need(t['token']==self.token and t['cost_ns']==price and
             t['paid_ns']==row['m']*DT and not t['issued'] and not t['authorized'],
             'trace binding')
        row.update(t=t,audit=ev,status=V.classify(ev['failures']))
        if ev['failures']:
            row['reason']=ev['failures'][0];return row
        if row.get('template_failure') or not ev['first']['stop_verified']:
            row.update(status='unresolved',reason='template/stop mismatch');return row
        if ch is not None:
            end,n=G.replay(ch['entry'],''.join(ch['words']))
            need(t['end_state']==end and n+sum(map(P.time_ns,ch['lead']))==price,
                 'chart price')
            if not G.accepts(end,goal):
                row.update(status='unresolved',reason='wrong terminal state');return row
        if not all(P.hits(q,V.physical(goal)) for q in
                   (t['end'],t['packets'][-1]['nav_cut'],t['packets'][-1]['cut'])):
            row.update(status='unresolved',reason='terminal drift');return row
        need(all(tag=='direct' or (tag=='prior_only' and x in self.d.zone)
                 for x,tag in ev['cells']) and
             all(tag=='input_pass' or (tag=='prior_direction' and q[:2] in self.d.zone
                 and A.centre(q) in self.d.zone and q[:2] not in self.d.scorable)
                 for q,tag in ev['keys']),'unlicensed prior')
        row['cut']=wire_cut(t)
        row['eligible']=row['m']<=self.budget
        if not row['eligible']:row['reason']='past_deadline'
        row['seal']=identity(row)
        self._seal[id(row)]=(row,row['seal'])
        return row

    def cut(self,row):
        self.current()
        found=self._seal.get(id(row))
        need(found is not None and found[0] is row and found[1]==identity(row)
             and row['frame']==self.binding and row['goal']==self.target
             and row['eligible'] and row['price']<=self.budget*DT and
             row['status']=='verified' and row['audit']['first']['stop_verified']
             and row['cut']==wire_cut(row['t']),'not an eligible current whole motion')
        return row['cut'],self.now+DT

    def _book(self,kind,rows,info):
        good=[r for r in rows if r['eligible'] and r['status']=='verified']
        p=min((r['price'] for r in good),default=None)
        ties=[r for r in good if r['price']==p]
        status=('verified' if ties else 'budget' if info.get('status')=='budget' else
                'unresolved' if any(r['status'] in ('unresolved','unknown') for r in rows)
                or info.get('status')=='unknown' else
                'past_deadline' if any(r['status']=='verified' for r in rows) else
                'rejected' if rows else info.get('status','empty'))
        return dict(method=kind,rows=rows,info=info,selected=ties[0] if ties else None,
                    ties=tuple(r['id'] for r in ties),status=status,
                    issued=False,authorized=False)

    def _closed(self):
        self.current()
        if self.arrived():return 'already_at_goal'
        if not self.budget:return 'deadline'
        return None

    def menu(self,enhanced):
        self.current()
        need(type(enhanced) is bool,'entry switch')
        if enhanced in self._menus:return self._menus[enhanced]
        if not enhanced:
            base,stats=proof.entry_menu(self.d,self.grid,LEVEL)
            allrows=[('corner',u,tuple(a)) for u,a in base.items()]
            detail=dict(original=stats,extra=(),notes=())
        else:
            old,_,counts=self.menu(False)
            allrows=list(old)
            options=[];notes=[]
            ray,why=first_centre(self.root,self.d.low)
            if ray is not None:options.append(('ray',*ray))
            if why is not None:notes.append(why)
            pivots,why=pivot_options(self.root)
            options.extend(('pivot',*v) for v in pivots);notes.extend(why)
            extra=[]
            for kind,u,lead in options:
                r=self._route('entrance/'+kind,chart(u,lead),target=u)
                ok=r['status']=='verified' and self.grid.ok(u,'S',LEVEL)
                extra.append((kind,u,lead,r['status'],r['price'],r['reason'],ok))
                if ok and not any((u,lead)==(q,a) for _,q,a in allrows):
                    allrows.append((kind,u,lead))
            detail=dict(original=counts['original'],extra=tuple(extra),notes=tuple(notes))
        best={}
        for _,u,lead in allrows:
            if u not in best or sum(map(P.time_ns,lead))<sum(map(P.time_ns,best[u])):
                best[u]=lead
        res=(tuple(allrows),best,detail)
        self._menus[enhanced]=res
        return res

    def query(self,method='v1',*,enhanced=True):
        need(method in METHODS and type(enhanced) is bool,'method')
        label=method+('/plus' if enhanced else '/base')
        end=self._closed()
        if end:return self._book(label,[],dict(status=end))
        if label in self._books:return self._books[label]
        allrows,best,detail=self.menu(enhanced)
        graph=G.Graph()
        if method=='v1':
            for u,w,old,writer in self.bank:
                need(G.replay(u,w)==old[:2] and w,'bad old edge')
                graph.bank[u,w]=old
                graph.writers[u,w]=writer
        init=graph.refresh(self.d,self.grid,LEVEL)
        for (u,w),(v,n,live,_) in graph.bank.items():
            ok=all(self.grid.ok(at,c,LEVEL) for at,c in walk_atoms(u,w))
            need(live==ok==((w in graph.live.get(u,{}))) and
                 (not ok or graph.live[u][w]==(v,n)),'retraction vs fresh')
        if method=='v1':graph.launch(self.grid,LEVEL)
        def inputs(d,grid,level):
            need(d is self.d and grid.token==self.token and level==LEVEL,'seed mismatch')
            return dict(best),dict(detail['original'])
        # New global namespace per call. Neither original function nor module is edited.
        f=G.search
        search=FunctionType(f.__code__,dict(f.__globals__,entry_menu=inputs),
                            f.__name__,f.__defaults__,f.__closure__)
        win,rec=search(self.d,self.grid,graph,self.target,LEVEL,method,self.cap)
        seeds=tuple((z[2],z[3],z[4]) for z in graph.trail.events if z[0]=='seed')
        need(seeds==tuple((u,lead,sum(map(P.time_ns,lead))) for u,lead in best.items())
             and rec['work']<=self.cap,'actual root set')
        rows=[]
        charts=[('connection'+str(i),x) for i,x in enumerate(rec['connections'])]
        if win is not None:charts.append(('winner',win))
        for tag,ch in charts:
            u=ch['entry']
            need(best[u]==ch['lead'],'unbound lead')
            rows.append(self._route(label+'/'+tag,ch))
            for origin,v,lead in allrows:
                if v==u and lead!=ch['lead']:
                    rows.append(self._route(label+'/alternate/'+origin,dict(ch,lead=lead)))
        info=dict(status=rec['status'],work=rec['work'],pops=rec['pops'],
                  hybrid=rec['hybrid_pops'],calls=len(rec['clusters']),
                  hybrid_calls=len(rec['hybrid']),seeds=seeds,init=init,
                  attempted=rec['attempted_edges'],all_entries=len(allrows),
                  blocked=rec['blocks'],first_blocks=rec['examples'],
                  reused=rec.get('reused',0),origins=tuple((a,b,r.get('word')) for a,b,r in
                  rec['clusters']+rec['hybrid']),trail=key(graph.trail.events),
                  connections=len(rec['connections']))
        if method=='v1':
            self.next_bank=tuple((u,w,z,graph.writers.get((u,w))) for (u,w),z in graph.bank.items())
            info['bank_n']=len(self.next_bank)
        if not best:
            info['status']='no_certified_entry'
            info['entry_reasons']=detail['original']['failures']
        result=self._book(label,rows,info)
        self._books[label]=result
        return result

    def direct(self):
        end=self._closed()
        if end:return self._book('direct',[],dict(status=end))
        rows=[self._route('direct',seq=a) for a in P.direct(self.root,V.physical(self.target))]
        return self._book('direct',rows,dict(status='direct_menu' if rows else 'empty'))

    def recheck(self,oldrow):
        end=self._closed()
        if end:return self._book('residual',[],dict(status=end))
        prev=oldrow['frame']
        need(prev[0]==self.service and prev[1]+1==self.d.i and prev[2]==self.d.parent
             and prev[3]+DT==self.now and oldrow['goal']==self.target and
             oldrow['status']=='verified' and oldrow['eligible'] and
             oldrow['seal']==identity(oldrow) and oldrow['t']['token']==prev[2]
             and prev[2]!=self.token and oldrow['price']<=self.service.deadline_ns-prev[3]
             and oldrow['t']['root']==prev[4] and oldrow['audit']['first']['stop_verified']
             and oldrow['t']['level']==LEVEL and oldrow['audit']['passed']
             and wire_cut(oldrow['t'])==self.root,'wrong predecessor or physical cut')
        try:
            seq,ch=remainder_chart(oldrow['t'])
        except ValueError as exc:
            return self._book('residual',[],dict(status='unresolved',reason=str(exc)))
        r=self._route('residual',ch,seq if ch is None else None)
        if r['price']!=oldrow['price']-DT:
            r.update(status='unresolved',reason='residual price mismatch',eligible=False)
        return self._book('residual',[r],dict(status='rechecked'))


def walk_atoms(u,w):
    for c in w:
        yield u,c
        u=G.next_state(u,c)

