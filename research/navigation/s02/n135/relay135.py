"""N135/1 · pure static D. Station boundaries are actual packet stops."""
from itertools import product
from collections import Counter
from heapq import heappop,heappush
from math import hypot
from struct import pack

def need(x,reason):
    if not x:raise ValueError(reason)

def bits(p):
    return pack('<3db',*p).hex()

def bill(ns,dt):
    return ((ns+dt-1)//dt)*dt

def leg(S,d,grid,pose,entry,word,goal,clock_ns,deadline_ns):
    """One fully paid stop. The next call needs station, never metric(end)."""
    G=S.G
    need(grid.token==d.token and d.phase=='offline-D' and S.LEVEL=='paid' and
         S.P.hits(pose,S.proof.metric(entry)) and pose[3]==entry[3] and
         type(clock_ns) is int and type(deadline_ns) is int and
         d.end_ns<=clock_ns<deadline_ns and (clock_ns-d.end_ns)%S.DT==0 and
         (deadline_ns-clock_ns)%S.DT==0 and word and len(word)<=128,'scope or seam')
    v=entry;seq=[];n=0;reject=None
    for i,c in enumerate(word):
        need(c in 'FR+-' and v[:2]!=goal,'nonabsorbing leg')
        if reject is None and not grid.ok(v,c,'paid'):
            reject=(i,v,c,grid.category(v,c),tuple((k,d.read(k)) for k in G.key_readers(v,c)))
        n+=S.T.ns(v[2],c);seq.append(S.T.signed(v[2],c));v=G.next_state(v,c)
    need(v[:2]==goal and n<=128*S.DT,'wrong station or trace width')
    rid=S.key((d.token,bits(pose),entry,word,clock_ns,deadline_ns,goal))
    base=dict(id=rid,entry=entry,root=pose,clock_ns=clock_ns,word=word,end=v,
              nominal_ns=n,paid_ns=bill(n,S.DT),end_ns=clock_ns+bill(n,S.DT),
              status='unresolved',template_rejection=reject,failures=(),
              authorized=False,issued=False)
    try:
        tr=S.B.trace(d.token,rid,'paid',pose,tuple(seq),entry=entry,words=(word,))
        checks=S.B.assess(tr,d.source,d.read)
    except ValueError as exc:
        return dict(base,reason=str(exc))
    pk=tr['packets'];end=pk[-1]['nav_cut'];first=pk[0]
    need(n==tr['cost_ns'] and tr['paid_ns']==base['paid_ns'] and v==tr['end_state'] and
         tr['root']==pose and tr['token']==d.token and not tr['issued'] and not tr['authorized']
         and S.P.hits(end,S.proof.metric(v)) and S.P.hits(pk[-1]['cut'],end),
         'clock, chart, packet or pose disagreement')
    need(pk[0]['nav_start']==pose and all(z['end_ns']==(i+1)*S.DT and
         (i==0 or pk[i-1]['nav_cut']==z['nav_start']) for i,z in enumerate(pk)),'wire gap')
    stops=tuple(z[3] for z in tr['checks'] if z[0]=='wire_stop')
    fail=checks['failures']
    need(stops and stops[-1]==base['paid_ns'] and
         all(z['end_ns'] in stops for z in pk),'unverified cut')
    status=S.V.classify(fail)
    if status=='verified':
        need(reject is None and checks['first']['stop_verified'] and
             grid.ok(v,'S','paid') and grid.ok(entry,'S','paid'),'mask or stop discrepancy')
        if base['end_ns']>deadline_ns:status='late'
    return dict(base,status=status,station=end,station_bits=bits(end),first=first,
                cut=first['nav_cut'],first_pass=checks['first']['stop_verified'],
                last_pass=not any(f[1] in ('wire_stop','unwrapped_stop') and
                   f[4]==base['paid_ns'] for f in fail),failures=fail,
                prior=len(checks['prior']),keys=checks['keys'],body_cells=len(checks['cells']),
                stops_ns=stops,packets=pk,expanded_sha=S.key(tr['checks']))

def meet(s,t,vec,spin):
    # For the first two runs Cramer's rule suffices. With three, enumerate
    # the first signed count, never a chosen station posture.
    dx=t[0]-s[0];dy=t[1]-s[1]
    if len(vec)==1:
        a,b=vec[0];n=dx//a if a else dy//b
        if (a*n,b*n)==(dx,dy):return (n,)
        return
    if len(vec)==3:
        dx-=spin*vec[0][0];dy-=spin*vec[0][1]
    (a,b),(i,j)=vec[-2:]
    det=a*j-i*b
    if not det:return
    m,x=divmod(dx*j-dy*i,det);n,y=divmod(a*dy-b*dx,det)
    if x or y:return
    return ((spin,) if len(vec)==3 else ())+ (m,n)

class Budget(Exception):pass

def menu(S,u,goal,ns,turns,meter,cap):
    """Net monotone blocks, both drive signs. Completeness only with separate proof."""
    minimum=min(S.T.ns(h,'F') for h in range(16))
    for r in range(turns+1):
        for rotations in product('+-',repeat=r):
            heads=[u[2]]
            for c in rotations:
                heads.append((heads[-1]+(1 if c=='+' else -1))%16)
            vectors=tuple(S.T.V[h] for h in heads)
            bound=ns//minimum
            for b in (range(-bound,bound+1) if r==2 else (0,)):
                if meter['tests']>=cap:raise Budget
                meter['tests']+=1
                solution=meet(u,goal,vectors,b)
                if not solution or not solution[-1]:continue
                chunks=[];dt=0
                for i,n in enumerate(solution):
                    h=heads[i];c='F' if n>=0 else 'R'
                    chunks.append(c*abs(n));dt+=abs(n)*S.T.ns(h,c)
                    if i<r:
                        chunks.append(rotations[i]);dt+=S.T.ns(h,rotations[i])
                if dt>ns:continue
                w=''.join(chunks)
                v=u
                for c in w:
                    if v[:2]==goal:break
                    v=S.G.next_state(v,c)
                else:
                    need(v[:2]==goal,'signed count error')
                    meter['candidates']+=1
                    yield w,r

def book(S,d,grid,start,A,B,deadline_ns,cap=3000):
    """Calculate directed arrivals and continuations without substituting a nominal root."""
    need(0<cap<=3000 and A!=B and start[:2]!=A and
         S.P.hits(d.root,S.proof.metric(start)) and all(q in d.unvisited for q in (A,B)),
         'initial qualification')
    meter=Counter();first=[];pairs=[];memo={};groups={}
    dt=S.DT;total=deadline_ns-d.end_ns
    # Endpoint displacement, independent of scoring or a reference answer.
    tail=bill(40_000_000*max(abs(x-y) for x,y in zip(A,B)),dt)
    partial=False
    try:
        for w,r in menu(S,start,A,total-tail,2,meter,cap):
            a=leg(S,d,grid,d.root,start,w,A,d.end_ns,deadline_ns)
            first.append(a)
            if a['status']!='verified':continue
            # Same motion cost, stop time, exact FP state (including signed zeros),
            # version, chart state, goal and admissible continuation library.
            k=(d.token,a['station_bits'],a['end'],a['end_ns'],a['nominal_ns'],
               B,deadline_ns,2-r)
            groups.setdefault(k,[]).append(w)
            if k not in memo:
                suffix=[]
                for z,_ in menu(S,a['end'],B,deadline_ns-a['end_ns'],2-r,meter,cap):
                    b=leg(S,d,grid,a['station'],a['end'],z,B,a['end_ns'],deadline_ns)
                    suffix.append(b)
                memo[k]=suffix
            for b in memo[k]:
                need(bits(b['root'])==a['station_bits'] and b['entry']==a['end'] and
                     b['clock_ns']==a['end_ns'],'mixed seam')
                pairs.append(dict(left=w,right=b['word'],seam=S.key(k),tail_id=b['id'],
                                  status=b['status'],ns=a['nominal_ns']+b['nominal_ns'],
                                  paid_ns=a['paid_ns']+b['paid_ns']))
    except Budget:
        partial=True
    good=sorted((v for v in first if v['status']=='verified'),
                key=lambda a:(a['paid_ns'],a['nominal_ns'],a['word']))
    earliest=[v for v in good if v['paid_ns']==good[0]['paid_ns']]
    policies={}
    for label,subset in (('single',good[:1]),('earliest',earliest),('postures',good)):
        names=[v['word'] for v in subset]
        valid=[p for p in pairs if p['left'] in names and p['status']=='verified']
        best=min(((p['paid_ns'],p['ns']) for p in valid),default=None)
        policies[label]=dict(arrivals=names,best=best,
              tied=[(p['left'],p['right']) for p in valid if (p['paid_ns'],p['ns'])==best],
              status='budget' if partial else 'quotation' if valid else 'empty_in_menu')
    return dict(status='budget' if partial else 'bounded_menu',tests=dict(meter),
                first=first,pairs=pairs,groups=[(S.key(k),v) for k,v in groups.items()],
                tails=[b for line in memo.values() for b in line],policies=policies)

def product_search(S,d,grid,start,A,B,deadline_ns,*,cold=False,cap=3000):
    """Joint nominal chart, unit actions. No dependency on macro labels or optimum."""
    need(0<cap<=3000 and grid.token==d.token,'wrong domain')
    if cold:grid=S.M.Masks(d)
    def estimate(u,stage):
        if cold:return 0
        x,y=u[:2];g=(A,B)[stage]
        # Distances rounded down with 2 ns margin per grid unit, as in N125.
        lb=int(39_999_998*hypot(g[0]-x,g[1]-y))
        if not stage:lb+=int(39_999_998*hypot(B[0]-A[0],B[1]-A[1]))
        return lb
    q=[(estimate(start,0),0,0,start,'','')];best={(0,start):0};work=0;reads=0
    denied=Counter()
    while q:
        _,cost,stage,u,a,b=heappop(q)
        if cost!=best.get((stage,u)):continue
        if work==cap:return dict(status='budget',pops=work,reads=reads,blocks=dict(denied))
        work+=1
        if stage and u[:2]==B:
            one=leg(S,d,grid,d.root,start,a,A,d.end_ns,deadline_ns)
            if one['status']!='verified':
                return dict(status='unresolved_prefix',pops=work,first=one)
            two=leg(S,d,grid,one['station'],one['end'],b,B,one['end_ns'],deadline_ns)
            need(one['paid_ns']+two['nominal_ns']==cost,'nominal product')
            return dict(status='verified' if two['status']=='verified' else 'unresolved_suffix',
                        pops=work,reads=reads,blocks=dict(denied),words=(a,b),
                        paid_ns=one['paid_ns']+two['paid_ns'],
                        nominal_ns=one['nominal_ns']+two['nominal_ns'],first=one,second=two)
        for c in S.T.CMDS:
            reads+=1
            if not grid.ok(u,c,'paid'):
                denied[grid.category(u,c)]+=1
                continue
            v=S.G.next_state(u,c);n=cost+S.T.ns(u[2],c)
            post=stage or int(v[:2]==A)
            if post!=stage:n=bill(n,S.DT)
            if n+estimate(v,post)>deadline_ns-d.end_ns or n>=best.get((post,v),10**30):continue
            best[post,v]=n
            heappush(q,(n+estimate(v,post),n,post,v,a if stage else a+c,b+c if stage else b))
    return dict(status='nominal_deadline_exhausted',pops=work,reads=reads,blocks=dict(denied))
