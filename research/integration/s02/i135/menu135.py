"""D-only I133 selector: the same finite books; bound peak by lossless event-prefix views."""
from research.integration.s02.i133.road133 import T, need, digest, _residual, _view, hypot
from research.sim.s02.p102 import join102 as J
from fractions import Fraction
from collections import defaultdict

# Keep the I133 offer order verbatim. First-hit sets for shorter intervals are
# views of their own longest eligible interval on this page, never a later page.
def options(b,d,graph,grid,nav,limit,cap,remaining,carry):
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
            offers.append(dict(meta=row,t=t,packets=route,events=None,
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
    book=dict(sources=sources,targets=goals,deferred=goals[limit:],queries=runs,terms=log,
              feedback=tuple(graph.feedback),trail_count=len(graph.trail.events),
              trail_sha=digest(graph.trail.events),links=tuple(graph.trail.offers),
              all_paths_enumerated=False)
    # Only read genuine occurrences. _view is a forecast made from this
    # delivered page. No ray casts, labels or geometry of a future frame.
    by_source=defaultdict(list)
    for j,o in enumerate(offers):
        by_source[o['meta']['route_id']].append(j)
    curves={}
    for rid,indices in by_source.items():
        ps=max((offers[j]['packets'] for j in indices),key=len)
        events=views.events(ps)
        curves[rid]=events
        for j in indices:
            o=offers[j]; n=len(o['packets'])
            need(J.same(o['packets'],ps[:n]),'prefix source drift')
            o['events']=[v for v in events if v[0]<=n*T]
    views.cache.clear()
    book['curves']=curves
    return offers,book,carry_ix


def rank(b,d,offers,book,remaining):
    # B4, count, rate and nearest are *per occurrence* scalars. Merge all
    # exact local maximizers with equal score (including zero at the deadline).
    # Whole common-clock identity dictionary, even across chunk boundaries.
    H=remaining*T
    seen=tuple(sorted(b.F.identity(x) for x in d.direct))
    names={k:i for i,k in enumerate(sorted(set(seen)|{
           k for events in book['curves'].values() for _,k in events}))}
    known=sorted(names[k] for k in seen)
    keys=('B4','cumulative','rate','nearest','head_rate','head_count')
    best={key:None for key in keys}
    ties={key:[] for key in keys}
    heads=[]; metrics=[]; aliases=defaultdict(list); trail={}
    def account(start,rows):
        req=dict(budget_ns=H,seen=known,words=rows,complete=True)
        ans=b.R.offline(req,method='B4')
        for r in ans['metrics']:
            metrics.append(dict(r,index=r['index']+start))
        for key in keys:
            v=ans['ordinary'][key]
            if v['score'] is None:continue
            f=Fraction(*v['score'])
            if best[key] is None or f>best[key]:
                best[key]=f;ties[key]=[]
            if f==best[key]:ties[key].extend(start+j for j in v['ties'])
    rows=[]; start=size=0
    for j,o in enumerate(offers):
        if rows and size+len(o['events'])>21000:
            account(start,rows);rows=[];start=j;size=0
        w=tuple(b.R.ident.motion(p['effective']) for p in o['packets'])
        ev=sorted([t,names[k]] for t,k in o['events'])
        # Compare actual per-delivery deltas for *every* physical prefix.
        by=defaultdict(list)
        for t,k in ev:by[t].append(k)
        for z in range(1,len(w)+1):
            mark=digest(by[z*T])
            need(trail.setdefault(w[:z],mark)==mark,'cross-group prefix drift')
        aliases[w].append(j);heads.append(w[0])
        rows.append(dict(word=list(w),events=ev,cost_ns=len(w)*T));size+=len(ev)
    if rows:account(start,rows)
    def order(j):return b.profile(offers[j]['packets'][0]),len(offers[j]['packets']),j
    out={}
    for key,z in best.items():
        js=ties[key]
        out[key]=dict(score=None if z is None else (z.numerator,z.denominator),
             ties=js,heads=sorted({heads[j] for j in js}),rep=min(js,key=order,default=None),
             original=min(js,key=lambda j:(len(offers[j]['packets']),j),default=None))
    book.update(ordinary=out,metrics=metrics,aliases=list(aliases.values()),
                word_heads=heads,seen_count=len(known),anonymous_key_sha=digest(tuple(names)),
                budget_ns=H)
    return out


def admission(b,offers,book):
    fails=[]
    for j,o in enumerate(offers):
        if o['meta']['kind']!='route':continue
        try:
            price=J.word102(b.C,b.C.wire,o['t'])
            for p in o['packets']:J._compatible(b.C,b.C.wire,p)
        except ValueError as exc:
            fails.append((j,str(exc)));continue
        book['declined_at_admission']=fails
        need(price.paid_ns==o['meta']['wire_ns'],'entry price drift')
        return j
    book['declined_at_admission']=fails
    return None


def decide(b,d,offers,book,carry_ix,rule,remaining):
    scores=rank(b,d,offers,book,remaining)
    base=scores['B4']
    hold=d.i>0 and rule=='hold' and carry_ix is not None
    k=admission(b,offers,book) if d.i==0 else carry_ix if hold else base['rep']
    book.update(hold=hold,old_remaining_index=carry_ix,selected=k,
                representative_override=base['original']!=k)
    if k is None:
        if not d.i:book['stop']='no_admissible_complete_source'
        elif offers:book['stop']='no_predicted_service'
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
    need(b.R.ident.motion(p['effective'])==book['word_heads'][k], 'first packet drift')
    book['first']=p
    book['predicted_first']=tuple(key for dt,key in offer['events'] if dt==T)
    book['selected_literal']=(t['controls'],t['chart'],tuple(q['effective'] for q in route))
    nxt=(t,r['goal'],r['start']+1,r['end']) if len(route)>1 else None
    return p,nxt
