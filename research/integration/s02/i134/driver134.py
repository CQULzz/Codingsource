"""I134, model-only. R2 foreground caller supplies the checks and output directory."""
from pathlib import Path
from hashlib import sha256
from time import process_time_ns as cpu, monotonic_ns as wall
from math import hypot
from collections import Counter
from itertools import combinations
from fractions import Fraction
import json
import sys
from research.integration.s02.i133 import road133 as R
from research.strategy.s02.e111 import switch as S

T,need,digest=R.T,R.need,R.digest
SCREENS=((-38,-13,25),(-9,19,-28),(18,47,29))
STEPS,SITES,CAP=16,2,4500
GROUPS=((('v1','B4'),('layered','B4'),('v1','hold'),('layered','hold')),
        (('full','B4'),('v1','E111'),('layered','E111')))
H=Path(__file__).resolve().parent
W=Path.cwd()


def fallback(o):
    if isinstance(o,(set,frozenset)):return sorted(o)
    if isinstance(o,Fraction):return [o.numerator,o.denominator]
    raise TypeError(type(o).__name__)


def dump(f,data):
    json.dump(data,f,separators=(',',':'),allow_nan=False,default=fallback)
    f.write('\n')
    f.flush()


def rle(body):
    out=[]
    for x,y in body:
        if out and out[-1][0]==x and out[-1][2]+1==y:out[-1][2]=y
        else:out.append([x,y,y])
    return out


def lineage(b,graph,tape,ch,t):
    # One source may be a connection captured before a goal popped.
    original,idx=tape.pending[id(ch)]
    mode,sid,pop,seed,slots,tail=tape.events[idx]
    e=tape.events
    need(original is ch and mode=='chart' and e[seed][:4]==('seed',sid,ch['entry'],tuple(ch['lead'])),
         'wrong chain start')
    pieces=[];u=ch['entry'];n=e[seed][4]
    need(n==sum(map(b.P.time_ns,ch['lead'])) and len(slots)+int(tail is not None)==len(ch['words']),
         'unpaid entry')
    keep={idx,sid,pop,seed}
    for z,w in enumerate(ch['words']):
        v,dt=b.G.replay(u,w)
        if z<len(slots):
            m=slots[z];rel=e[m]
            need(rel[:2]==('relax',sid) and rel[3:7]==(u,w,v,dt),'relaxation provenance')
            keep.update((m,rel[2]))
            ref=rel[-1]
        else:ref=tail
        tag='atom'
        if ref is not None:
            token,k=ref
            need(token==tape.token and e[k][0] in ('write','renew') and e[k][2:6]==(u,w,v,dt),
                 'unpriced old edge')
            tag=e[k][0]+'/'+e[k][6];keep.add(k)
            if e[k][0]=='write' and e[k][7] is not None:
                writer=e[k][7];keep.add(writer)
                if e[k][6] in ('cluster','hybrid'):
                    trial=e[writer]
                    need(trial[0]=='trial' and trial[3]==e[k][6] and trial[5]==(dt,w),
                         'not the winning trial')
                    keep.add(writer-1)
        pieces.append((n,n+dt,u,w,v,tag,ref))
        u,n=v,n+dt
    need(n==t['cost_ns'] and u==t['end_state'],'wrong chart endpoint')
    return dict(chart_slot=idx,entry_ns=e[seed][4],pieces=pieces,
                events=[(k,e[k]) for k in sorted(keep)])


def _basis(t,a,end,b,d):
    # Full ordered ledger for this origin, including the true residual root.
    seq,ev,checks=R._residual(b,d,t,a,end)
    types={};bounds=[]
    for kind,j,i,until,body,keys in checks:
        if body not in types:types[body]=len(types)
        # monotone cut test for a positive overlap with this nominal primitive
        if until is not None:at=until
        elif kind in ('entry_stop','root_stop'):at=0
        else:at=max(0,t['primitives'][i]['start_ns']-a*T)+1
        bounds.append((kind,j,i,until,types[body],keys,at))
    need(all(0<=v[-1]<=(end-a)*T for v in bounds),'cut exceeds old service')
    audit=dict(bodies=[rle(q) for q in types],checks=bounds,keys=ev['keys'],
               classes=Counter(y for x,y in ev['cells']),failures=ev['failures'],
               prior_count=len(ev['prior']),prior_keys=sum(len(x)==4 for x in ev['prior']),
               first=ev['first'],passed=ev['passed'],sha=digest(bounds))
    return seq,ev,checks,audit


def menu(b,d,graph,grid,nav,left,carry,check):
    def dist(x):return hypot(x[0]*.04-d.root[0],x[1]*.04-d.root[1])
    targets=sorted((x for x in graph.probes if x in d.unvisited and d.source(x)=='direct'
                    and dist(x)>b.V.RADIUS),key=lambda x:(dist(x),x))
    sources={};offers=[];rows=[];queries=[];tape=graph.trail
    view=R._view(d)
    def take(t,goal,a,end,origin,chain):
        rid=t['route_id']
        need(rid not in sources,'duplicate origin')
        seq,ev,checks,proof=_basis(t,a,end,b,d)
        sources[rid]=dict(goal=goal,origin=origin,token=t['token'],lineage=chain,
            chart=t['chart'],controls=t['controls'],root=t['root'],primitives=t['primitives'],
            segments=t['segments'],cost_ns=t['cost_ns'],paid_ns=t['paid_ns'],
            packets=t['packets'],a=a,end=end,proof=proof)
        def add(z,kind,first=False):
            n=z-a
            ids=tuple(h for h,v in enumerate(proof['checks']) if
                     (b.C._first_check(v[0],v[3]) if first else v[-1]<=n*T))
            allowed=set(ids)
            failures=tuple(f for f in ev['failures'] if f[0] in allowed)
            need(any(checks[i][0]=='wire_stop' and checks[i][3]==n*T for i in ids),'no cut stop')
            if first:need((not failures)==ev['first']['stop_verified'],'separate first mismatch')
            if z==end and not first:need(ev['passed']==(not failures),'whole mismatch')
            r=dict(id=len(rows),route_id=rid,goal=goal,origin=origin,version=d.token,
                  start=a,end=z,kind=kind,fits=n<=left,terminal=z==len(t['packets']),
                  cut=seq[n-1]['cut'],service_pose=t['end_state'],wire_ns=n*T,
                  pad_ns=seq[n-1]['pad_ns'],nominal_full_ns=t['cost_ns'],
                  checks=ids,fail_indices=[f[0] for f in failures],
                  status=b.V.classify(failures))
            rows.append(r)
            if failures or n>left:return None
            k=r['index']=len(offers)
            route=seq[:n]
            offers.append(dict(meta=r,t=t,packets=route,events=view.events(route),first_only=first,
                               checked=tuple(checks[i] for i in ids)))
            return k
        idx=add(end,'continuation' if a else 'route')
        if end-a>1:add(a+1,'packet_stop',True)
        for z in range(a+2,min(end,a+left+1)):add(z,'prefix')
        if not a and not ev['passed'] and nav=='v1':
            bad={f[2] for f in ev['failures']}
            for j,_,_,u,_,w in t['segments']:
                if j>=0 and j in bad and w in graph.live.get(u,{}):
                    graph.reject(u,w,(rid,b.V.classify(ev['failures'])))
        return idx
    ix=None
    if carry:
        t,goal,a,end=carry
        ix=take(t,goal,a,end,'old_wire_rechecked',None)
    for g in targets[:SITES]:
        check()
        goal=b.V.goal4(g);start=cpu()
        answer,rec=b.G.search(d,grid,graph,goal,'paid',nav,CAP)
        elapsed=cpu()-start
        need(rec['work']<=CAP,'search allowance')
        rr={k:v for k,v in rec.items() if k!='connections'}
        queries.append(dict(goal=goal,heads=graph.probes[g],cpu_ns=elapsed,search=rr,
                       local=len(rec['connections']),returned=answer is not None))
        trials=[('connection',ch) for ch in rec['connections']]
        if answer is not None:trials.append(('answer',answer))
        for j,(origin,ch) in enumerate(trials):
            ctrl=b.V.controls(ch)
            rid=digest((d.token,nav,goal,j,origin,ctrl,ch))
            tape.offer(rid,ch)
            try:
                need(ctrl,'zero-length goal')
                t=b.C.trace(d.token,rid,'paid',d.root,ctrl,**ch)
                need(b.P.hits(t['end'],b.V.physical(goal)) and b.G.accepts(t['end_state'],goal)
                     and b.P.hits(t['packets'][-1]['cut'],b.V.physical(t['end_state'])),
                     'wire/nominal terminal')
                need(not (t['issued'] or t['authorized']),'model-only')
            except ValueError as exc:
                rows.append(dict(id=len(rows),route_id=rid,origin=origin,goal=goal,
                   chart=ch,controls=ctrl,version=d.token,status='unresolved',reason=str(exc)))
                continue
            chain=lineage(b,graph,tape,ch,t)
            take(t,goal,0,len(t['packets']),origin,chain)
    req=project(b,d,offers,left)
    book=dict(probes=list(graph.probes.items()),targets=targets,deferred=targets[SITES:],
             sources=sources,terms=rows,queries=queries,menu=req,old_index=ix,
             graph_feedback=graph.feedback,trail_offers=tape.offers,
             trail_counts=Counter(e[0] for e in tape.events),bank=len(graph.bank),
             all_paths_enumerated=False)
    return offers,book,ix


def project(b,d,offers,left):
    return b.R._project(offers,tuple(sorted(b.F.identity(q) for q in d.direct)),left*T,True)


def score(req):
    table=S.e111_score(req)
    need(table['status']=='OK','prediction aliases or incomplete score table')
    seen=set(req['seen']);eligible={}
    for j,(r,s) in enumerate(zip(req['words'],table['rows'],strict=True)):
        # Independent cumulative count staircase, including zero-weight last arrivals.
        got=set();area=0;when=Counter()
        for at,k in r['events']:
            if k not in seen and k not in got:got.add(k);when[at]+=1
        n=0
        for t in range(T,req['budget_ns']+1,T):
            area+=n*T;n+=when[t]
        need((s['index'],s['count'],s['area_key_ns'])==(j,n,area),'E111 score disagreement')
        if n:eligible[j]=area
    best=max(eligible.values(),default=None)
    ties=[i for i,v in eligible.items() if v==best]
    heads=sorted({req['words'][j]['word'][0] for j in ties})
    return table,dict(value=best,indices=ties,heads=heads)


def decide(b,d,old,offers,book,ix,rule,left,tail):
    req=book['menu'];after,ra=score(req)
    result=b.R.offline(req,method='B4')
    need(result['choice']['ties']==ra['indices'],'B4 disagreement')
    def order(j):
        q=offers[j]['packets']
        return b.profile(q[0]),len(q),j
    def pick(ties):return min(ties,key=order,default=None)
    reps={'B4':pick(ra['indices'])}
    others={}
    for name in ('rate','cumulative'):
        from research.strategy.s02.e91 import policy
        answer=policy.choose(req,name)
        need(answer['ties']==result['ordinary'][name]['ties'] and
             answer['score']==result['ordinary'][name]['score'],'ordinary mismatch')
        others[name]=answer;reps[name]=pick(answer['ties'])
    reps['hold']=ix if ix is not None else reps['B4']
    prior=None
    if old is None:
        need(not tail and ix is None,'initial old intent')
        reps['E111']=reps['B4']
    else:
        view=R._view(old)
        past=project(b,old,[dict(packets=v['packets'],events=view.events(v['packets'])) for v in offers],left)
        before,rb=score(past)
        context=all((a['word'],a['cost_ns'])==(c['word'],c['cost_ns']) for a,c in
                    zip(req['words'],past['words'],strict=True))
        same=all(o['packets'][0]['start']==d.root and o['meta']['version']==d.token for o in offers)
        isolated=(old.i+1==d.i and d.parent==old.token and d.token!=old.token and
                  old.direct<=d.direct and old.latched<=d.latched and past['budget_ns']==req['budget_ns'])
        need(context and same and isolated,'counterfactual mismatch')
        status='FINISHED'
        if tail:
            r=book['terms'][0]
            need(r['kind']=='continuation' and r['fits'],'lost paid suffix')
            t=book['sources'][r['route_id']]
            expected=[b.R.ident.motion(p['effective']) for p in t['packets'][r['start']:r['end']]]
            need(tail==expected,'old intention replaced')
            status={'verified':'VALID','unknown':'UNVERIFIED','rejected':'REJECTED'}[r['status']]
            need((status=='VALID')==(ix is not None),'lost continuation')
            if ix is not None:need(req['words'][ix]['word']==tail,'old alias substitution')
        review=dict(same_context=context and same,isolated_update=isolated,tail_status=status)
        ans=S.e111_decide(before,after,tail,review)
        need(ans.get('execution_authority') is False,'unauthorized')
        active=(status=='VALID' and bool(rb['heads']) and bool(ra['heads']) and
                tail[0] in rb['heads'] and tail[0] not in ra['heads'])
        if 'before' in ans:
            for side,test in ((ans['before'],rb),(ans['after'],ra)):
                need(set(side['heads'])==set(test['heads']) and side['value']==test['value']
                     and side['indices']==test['indices'],'E111 favorable tie mismatch')
        abstain=ans['status']=='ABSTAIN'
        if status=='UNVERIFIED':need(abstain,'unreviewed authorization')
        need(bool(ans.get('active_switch'))==active,'active switch mismatch')
        enumerated=None if abstain else (ix if ix is not None and not active else reps['B4'])
        if abstain:k=None
        elif ans['status'] in ('KEEP','KEEP_TRANSIT'):
            k=ix
            need(k is not None and ans['recommended_word']==tail,'keep not old')
        else:
            k=pick(ans['after']['indices'])
            need(ans['recommended_word']==ans['after']['representative'],'wrong raw selection')
        need(k==enumerated,'E111 and simple enumeration disagree')
        reps['E111']=k
        prior=dict(old=old.token,current=d.token,before_menu=past,review=review,
                   e111=ans,rank_before=rb,rank_after=ra,ordinary=enumerated,
                   same_policy_equal=(not abstain and k==enumerated),
                   old_intent=tail,active=active)
    k=reps[rule]
    book.update(B4=result,other_answers=others,reps=reps,comparison=prior,selected=k,
        shadow_first={m:None if u is None else req['words'][u]['word'][0] for m,u in reps.items()})
    if k is None:
        if rule=='E111' and prior and prior['e111']['status']=='ABSTAIN':why='E111_abstained'
        elif offers:why='no_predicted_service'
        elif not book['targets']:why='no_measured_vertex'
        elif any(x['search']['status']=='budget' for x in book['queries']):why='budget_unresolved'
        else:why='no_certified_offer'
        book['stop']=why
        return None,None,[],[]
    o=offers[k];r=o['meta'];t=o['t']
    route,ev,checks=R._residual(b,d,t,r['start'],r['end'])
    if o['first_only']:
        checks=tuple(v for v in checks if b.C._first_check(v[0],v[3]))
        ev=b.C.assess(dict(level='paid',checks=checks,packets=route),d.source,d.read)
    need(checks==o['checked'] and ev['passed'] and ev['first']['stop_verified'] and route==o['packets']
         and r['version']==d.token and r['fits'],'selection drift')
    w=req['words'][k]['word'];pkt=route[0]
    need(b.R.ident.motion(pkt['effective'])==w[0],'paid head drift')
    book['review']=dict(first=ev['first'],prior_cells=sum(len(q)==2 for q in ev['prior']),
        prior_directions=sum(len(q)==4 for q in ev['prior']),chosen=r,
        identity=w,expected=o['events'],intent_changed=bool(tail and tail[0]!=w[0]))
    nxt=(t,r['goal'],r['start']+1,r['end']) if len(route)>1 else None
    return pkt,nxt,w[1:],[q for at,q in o['events'] if at==T]


def overlap(history,a,b):
    """Diagnostic: opposite, collinear overlap with union of all previous translated fragments."""
    dx,dy=b[0]-a[0],b[1]-a[1]
    length=hypot(dx,dy)
    if not length:return 0.
    ux,uy=dx/length,dy/length
    intervals=[]
    for s,t in history:
        def xy(p):
            x,y=p[0]-a[0],p[1]-a[1]
            return x*ux+y*uy,x*uy-y*ux
        p,k=xy(s);q,m=xy(t)
        if max(abs(k),abs(m))<=1.e-9 and q<p:
            l,r=max(0.,q),min(length,p)
            if l<r:intervals.append((l,r))
    total=hi=0.
    for l,r in sorted(intervals):
        total+=max(0.,r-max(l,hi));hi=max(hi,r)
    history.append((a,b))
    return total


def diagnostics(d,book,offers,rule):
    metrics=Counter()
    for x in book['queries']:
        s=x['search'];metrics['queries']+=1;metrics['q_'+s['status']]+=1
        for k in ('pops','work','hybrid_pops','reused'):metrics[k]+=s[k]
        for key in ('clusters','hybrid'):
            metrics[key+'_calls']+=len(s[key])
            metrics[key+'_solutions']+=sum(z.get('word') is not None for u,v,z in s[key])
    for r in book['terms']:
        metrics['term_'+r['status']]+=1
        if not r.get('fits',True):metrics['over']+=1
    metrics['offers']=len(offers)
    metrics['aliases']=len(offers)-len(book['B4']['aliases'])
    metrics['feedback']=len(book['graph_feedback'])
    metrics['deferred']=len(book['deferred'])
    heads=book['shadow_first'];cmp=book['comparison']
    if cmp:
        out=cmp['e111']
        metrics['E_'+out['status']]+=1
        metrics['E_eq']+=int(cmp['same_policy_equal'])
        metrics['E_disjoint']+=int(out.get('best_heads_disjoint',False))
        metrics['E_active']+=int(cmp['active'])
        metrics['same_head_retail']+=int(out.get('same_head_retail_available',False))
        metrics['valid_tail']+=int(cmp['review']['tail_status']=='VALID')
        metrics['E_hold_diff']+=int(heads['E111']!=heads['hold'])
        metrics['E_B4_diff']+=int(heads['E111']!=heads['B4'])
    for m in ('hold','rate','cumulative'):
        metrics['B4_'+m+'_diff']+=int(heads[m]!=heads['B4'])
    k=book['selected']
    co=book['B4']['ordinary']['B4']
    known_words=[(w['word'],w['cost_ns'],w['events']) for w in book['menu']['words']]
    row=dict(page=d.i,menu=digest(known_words),choices=heads,chosen=heads[rule],
             best=co['heads'],ties=co['ties'],targets=book['targets'][:SITES],
             prior_tail=cmp['old_intent'] if cmp else [],
             active=bool(cmp and cmp['active']),disjoint=bool(cmp and cmp['e111'].get('best_heads_disjoint')),
             comparison=cmp['e111']['status'] if cmp else 'initial',
             terms=len(book['terms']),offers=len(offers))
    if k is not None:
        o=offers[k];r=o['meta']
        row.update(index=k,goal=r['goal'],terminal=r['terminal'],end=r['cut'],origin=r['origin'],
                   word=book['menu']['words'][k]['word'],source=r['route_id'],kind=r['kind'])
        metrics['selected_'+r['origin']]+=1
        metrics['selected_'+r['kind']]+=1
        metrics['selected_terminal']+=int(r['terminal'])
        metrics['selected_changed']+=int(book['review']['intent_changed'])
        metrics['paid_prior_dirs']+=book['review']['prior_directions']
        metrics['paid_prior_cells']+=book['review']['prior_cells']
        chain=book['sources'][r['route_id']]['lineage']
        if chain:
            row['writers']=[s[5] for s in chain['pieces']]
            for lo,hi,u,w,v,src,ref in chain['pieces']:
                if lo<r['end']*T:
                    metrics['proposed_'+src]+=1
                if lo<T:
                    metrics['head_ns_'+src]+=min(T,hi)-lo
            metrics['head_ns_entry']+=min(T,chain['entry_ns'])
        elif r['start']>0:
            metrics['head_ns_carry']+=T
    return row,metrics


def run(b,rays,nav,rule,check,near_limit):
    model=digest(('I134',SCREENS,STEPS,CAP,SITES,R.RIG))
    arm=digest((model,nav,rule))
    name=nav+'_'+rule
    start=cpu();tw=wall()
    graph=b.G.Graph()
    still=((T,0.,0.),)
    prev=dict(start=R.BASE,cut=R.BASE,parts=still,effective=b.wire(still),end_ns=T,pad_ns=0)
    obstacles={(x,y) for lo,hi,y in SCREENS for x in range(lo,hi+1)}
    poses=[];history=[];old=grid=carry=None;tail=[];expected=[]
    paid=[];choices=[];arrivals=[];goal_history={};summary=Counter();direct0=0
    stop='unsettled';timing=Counter()
    with (H/(name+'.jsonl')).open('x') as f:
        for i in range(STEPS+1):
            check()
            now=cpu();ts=wall()
            need(prev['start']==(old.root if old is not None else R.BASE) and prev['end_ns']==T and
                 b.R._trace(prev['start'],(prev,))==prev['cut'],'prior payment')
            if i:
                need(choices[-1]['chosen']==b.R.ident.motion(prev['effective']),'old order replaced')
            row=dict(arm=arm,model=model,nav=nav,rule=rule,page=i,prior_packet=prev,
                elapsed_ns=(i+1)*T,remaining_ns=(STEPS-i)*T,authorized=False,issued=False)
            conflict=sorted(R._sweep(b,prev)&obstacles)
            if conflict:
                stop='model_sweep_intersection'
                dump(f,dict(row,stop=stop,conflict=conflict))
                break
            obs=R._observe(b.F,prev,rays,SCREENS)
            root=prev['cut']
            poses.append(root)
            d=R._Geometry(b,arm,i,old,prev,obs,poses)
            measured={b.F.identity(q) for q in d.new}
            if not i:direct0=len(d.direct)
            due=set(expected)
            row.update(token=d.token,parent=d.parent,root=root,observed=d.delta,
              seen=len(d.direct),initial=direct0,total_new=len(d.direct)-direct0,
              hit=sorted(measured&due) if i else [],miss=sorted(measured-due) if i else [],
              unmet=sorted(due-measured),new=len(measured) if i else 0,veto=len(d.latched))
            if i:
                tr=b.R.ident.trace(prev['start'],prev['effective'])
                a=prev['start'];back=0.
                for _,end in tr['path']:
                    back+=overlap(history,a,end);a=end
                revisit=any(hypot(root[0]-q[0],root[1]-q[1])<=1.e-9 for q in poses[:-1])
                oldgoal=choices[-1]['goal']
                hit_goal=b.P.hits(d.root,b.V.physical(oldgoal))
                arrived=tuple((q,j) for q,j in goal_history.items() if b.P.hits(root,b.V.physical(q)))
                if arrived:arrivals.append((i,arrived,root))
                literal_done=len(choices[-1]['word'])==1
                if literal_done and choices[-1]['terminal']:
                    need(hit_goal and b.P.hits(root,b.V.physical(
                         choices[-1]['terminal_state'])),'claimed service drift')
                summary.update(dict(paid=1,new=len(measured),area=len(measured)*(STEPS-i),
                    zero=int(not measured),hit=len(row['hit']),miss=len(row['miss']),unmet=len(row['unmet']),
                    old_goal_hit=int(hit_goal),route_done=int(literal_done and choices[-1]['terminal']),
                    xy_revisit=int(revisit),turn=int(tr['rotation_rad']>0),back_m=back,
                    distance_m=tr['distance_m'],rotation_rad=tr['rotation_rad'],shifts=tr['shifts'],
                    stationary_ns=tr['stationary_ns']))
                row.update(integrated=tr,revisit=revisit,back_m=back,arrived=arrived,old_goal_hit=hit_goal)
                paid.append(dict(i=i,id=choices[-1]['chosen'],wire=prev['effective'],cut=root,
                    observation=digest(d.delta),new=len(measured),seen=len(d.direct)-direct0,
                    hit=len(row['hit']),miss=len(row['miss']),unmet=len(row['unmet'])))
            stopbox=b.A.root_box(d)
            row['root_check']=stopbox
            acquired=cpu();timing['model_and_root']+=acquired-now
            if i==STEPS or not stopbox['supported'] or near_limit():
                stop=('root_unverified' if not stopbox['supported'] else
                      'deadline_settlement_only' if i==STEPS else 'budget_pause')
                dump(f,dict(row,stop=stop));break
            fresh=b.M.Masks(d)
            update=graph.refresh(d,fresh,'paid')
            if grid is not None:update['world_delta']=b.V.reconcile(grid,fresh)
            grid=fresh
            if nav=='v1':graph.launch(grid,'paid')
            ready=cpu()
            offers,book,ix=menu(b,d,graph,grid,nav,STEPS-i,carry,check)
            quoted=cpu()
            packet,nxt,next_tail,pred=decide(b,d,old,offers,book,ix,rule,STEPS-i,tail)
            decided=cpu()
            c,m=diagnostics(d,book,offers,rule)
            c['root']=root;c['evidence']=digest((sorted(d.direct),sorted(d.latched),d.basis))
            if packet is not None:
                c['terminal_state']=offers[book['selected']]['meta']['service_pose']
                goal_history.setdefault(tuple(c['goal']),i)
            choices.append(c)
            summary.update(m);summary.update({'graph_'+k:v for k,v in update['counts'].items()})
            summary['decisions']+=1
            phase=dict(mask_graph=ready-acquired,menu=quoted-ready,decide=decided-quoted,
                       model_and_root=acquired-now)
            timing.update({k:v for k,v in phase.items() if k!='model_and_root'})
            row.update(graph=update,book=book,phase_cpu_ns=phase,decision_wall_ns=wall()-ts)
            if packet is None:stop=row['stop']=book['stop']
            written=cpu();dump(f,row);timing['write']+=cpu()-written
            if packet is None:break
            prev=dict(packet);carry=nxt;expected=pred;old=d;tail=next_tail
            del row,offers,book,update
    need(len(paid)==summary['paid'] and sum(x['new'] for x in paid)==summary['new'],'missed receipts')
    if stop=='deadline_settlement_only':
        need(sum(x['seen'] for x in paid[:-1])==summary['area'],'actual first arrivals')
    result=dict(name=name,model=model,arm=arm,rays=len(rays),initial=direct0,
                 scheduled=STEPS,not_paid=STEPS-len(paid),stopped=stop,summary=summary,paid=paid,
                 decisions=choices,arrivals=arrivals,cpu_ns=cpu()-start,wall_ns=wall()-tw,timing_ns=timing)
    with (H/(name+'.summary.json')).open('x') as f:dump(f,result)
    print(name,stop,'paid',len(paid),'new',summary['new'],'area',summary['area'],
          'active',summary['E_active'],'cpu',result['cpu_ns']/1e9,flush=True)
    return result


def compare(results):
    pairs=[]
    for x,y in combinations(results,2):
        prefix=0;first_menu=first_goal=None;cause='same_through_both';sample=None
        for j,(u,v) in enumerate(zip(x['decisions'],y['decisions'])):
            if u['root']!=v['root'] or u['evidence']!=v['evidence']:
                cause='history_diverged';break
            if first_menu is None and u['menu']!=v['menu']:first_menu=j
            if first_goal is None and u.get('goal')!=v.get('goal'):first_goal=j
            if u['chosen']!=v['chosen']:
                cause='different_head_or_stop'
                sample=dict(page=j,menu_equal=u['menu']==v['menu'],head=[u['chosen'],v['chosen']],
                            disjoint=bool(u['best'] and v['best'] and not set(u['best'])&set(v['best'])),
                            goals=[u.get('goal'),v.get('goal')],ties=[u['ties'],v['ties']])
                break
            if u['chosen'] is None:
                cause='both_halt';break
            if j>=min(len(x['paid']),len(y['paid'])):
                cause='missing_settlement';break
            a,c=x['paid'][j],y['paid'][j]
            if a['id']!=c['id'] or a['observation']!=c['observation'] or a['cut']!=c['cut']:
                cause='same_id_different_actual';break
            prefix+=1
        if cause=='same_through_both' and len(x['paid'])!=len(y['paid']):cause='incomplete'
        pairs.append(dict(arms=[x['name'],y['name']],matched=prefix,reason=cause,
                          first_menu=first_menu,first_goal=first_goal,fork=sample))
    return pairs


def unit(n,guard,cap,deadline):
    need(n in (1,2) and cap==900 and H==W/'research/integration/s02/i134','not registered here')
    guard()
    for line in (H/'INPUTS.sha256').read_text().splitlines():
        h,p=line.split('  ',1)
        need(sha256((W/p).read_bytes()).hexdigest()==h,'version drift '+p)
    b=R.bind133()
    rays=R.rays133((W/'research/sim/s02/p24/rig.json').read_bytes())
    def limit():return cpu()>=810_000_000_000 or wall()+100_000_000_000>=deadline
    outcomes=[]
    for nav,rule in GROUPS[n-1]:
        guard()
        if limit():break
        result=run(b,rays,nav,rule,guard,limit)
        outcomes.append(result)
        if result['stopped'] in ('model_sweep_intersection','budget_pause'):break
    guard()
    results=[r['name'] for r in outcomes]
    if n==2:
        for nav,rule in GROUPS[0]:
            p=H/(nav+'_'+rule+'.summary.json')
            if p.exists():outcomes.append(json.loads(p.read_text()))
    normalized=json.loads(json.dumps(outcomes,allow_nan=False,default=fallback))
    with (H/('pairs%02d.json'%n)).open('x') as f:
        dump(f,dict(current=results,comparisons=compare(normalized)))
    guard()

