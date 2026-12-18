"""No controls are issued. Check from the actual start without resetting at grid nodes."""
from math import floor,ceil,atan2,pi
from .masks import T,need,tile,actual
from ..n84.motion import (advance,geometry,evidence,time_ns,hits,direct,angle,next_state)
from ..n84.graph import seeds
from ..n84.access import HORIZON,TICK

def metric(v):
    return (v[0]*T.S,v[1]*T.S,T.TH[v[2]],v[3])

def literal(d,start,controls,level,*,expected=None,limit=2048):
    """Same N84 literal dependencies. No partial result if the audit limit is reached."""
    s=start;dt=0;waiting=set();prior=set();unseen=set();pd=set();allkeys=set();track=[]
    for n,a in enumerate(controls or ((0.,0.),)):
        if n>=limit:return dict(ok=False,reason='audit_budget')
        body,read=geometry(d.origin,s,a)
        # Audit BOTH the contracted lattice dependency and the continuous accumulated
        # pose. A literal rounding difference may not silently drop a chart reader.
        v=None
        if expected and n in expected:
            u,c,v=expected[n]
            if not hits(s,metric(u)):
                return dict(ok=False,reason='entry_pose_drift',index=n,at=s,expected=u)
            b,k=actual(u,c);body.update(b);read.update(k)
        proof=evidence(d,body,read)
        missing=proof['missing_keys']
        unpaid=all(d.read(k)[0]=='unresolved' for k in missing)
        if (proof['veto'] or proof['low'] or proof['unknown'] or proof['outside'] or not unpaid or
            (missing and level not in ('pending','possible')) or
            (proof['relies_on_prior'] and level in ('strict','pending'))):
            return dict(ok=False,reason='prior_excluded' if proof['ok'] else proof['reason'],
                        index=n,at=s,first_rejection=proof)
        waiting.update(missing);prior.update(proof['prior_only']);pd.update(proof['prior_direction'])
        allkeys.update(read);unseen.update(body.intersection(d.unvisited))
        if controls:
            dt+=time_ns(a);s=advance(s,a)
            if v is not None and not hits(s,metric(v)):
                return dict(ok=False,reason='exit_pose_drift',index=n,at=s,expected=v)
            track.append((dt,*s))
    return dict(ok=True,end=s,ns=dt,prior_cells=sorted(prior),prior_direction=sorted(pd),
                unpaid_keys=sorted(waiting),needed_windows=sorted({k[:2] for k in waiting}),
                touched_unvisited=sorted(unseen),keys=sorted(allkeys),trace=track)

def entry_menu(d,grid,level):
    """Attach to the enclosing world cell centres. Both drive signs; no snapped start.
    At a non-centre try rotation to the two bracketing chart heads after a paid shot.
    At a centre only paid alignment is needed. These are a finite subset of SE(2).
    """
    s=d.root;rows={};reasons={};attempts=0;first=None
    def submit(u,seq):
        nonlocal attempts,first
        attempts+=1
        try: cost=sum(time_ns(a) for a in seq)
        except ValueError:
            reasons['not_representable_ns']=reasons.get('not_representable_ns',0)+1
            return
        if not grid.ok(u,'S',level):
            reasons['landing_stop']=reasons.get('landing_stop',0)+1;return
        v=literal(d,s,seq,level)
        if not v['ok'] or not hits(v['end'],metric(u)):
            reason=v.get('reason','entry_drift')
            reasons[reason]=reasons.get(reason,0)+1
            if first is None:first=v
            return
        pair=cost,seq
        if u not in rows or pair<rows[u]:rows[u]=pair
    x,y=s[:2]
    for i in sorted({floor(x/T.S),ceil(x/T.S)}):
        for j in sorted({floor(y/T.S),ceil(y/T.S)}):
            if (i*T.S,j*T.S)==(x,y):
                for h,controls in seeds(s):submit((i,j,h,s[3]),controls)
                continue
            for sign in (-1,1):
                yaw=angle(atan2(j*T.S-y,i*T.S-x)+(pi if sign<0 else 0.))
                for h,_ in seeds((i*T.S,j*T.S,yaw,sign)):
                    u=(i,j,h,sign)
                    for seq in direct(s,metric(u)):submit(u,seq)
    return {k:v[1] for k,v in rows.items()},dict(attempts=attempts,accepted=len(rows),
                                  failures=reasons,first=first)

def witness(d,grid,answer,start,level):
    u=answer['entry'];lead=answer['lead'];steps=list(lead)
    links=[];word='';selected=[];crossings=0;expected={}
    for w in answer['segments']:
        a=u;start_i=len(steps);cost=0
        for c in w:
            need(grid.ok(u,c,level),'illegal arc')
            v=next_state(u,c)
            expected[len(steps)]=(u,c,v)
            if tile(u)!=tile(v):
                crossings+=1;selected.append((u,c,v,grid.category(u,c)))
            cost+=T.ns(u[2],c);steps.append(T.signed(u[2],c));u=v
        word+=w;links.append((a,u,w,cost,start_i,len(steps)))
    need(u==answer['end'],'wrong end state')
    check=literal(d,start,steps,level,expected=expected)
    if not check['ok']:
        return dict(status='undecided',cause='literal_recheck',failure=check)
    if check['ns']!=answer['cost_ns'] or not hits(check['end'],metric(u)):
        return dict(status='undecided',cause='integrated_end_or_price')
    if check['unpaid_keys'] or level in ('pending','possible'):
        return dict(status='conditional_only',optimistic_graph_cost_ns=check['ns'],
                    unpaid=check['unpaid_keys'],windows=check['needed_windows'],
                    entry=answer['entry'],entry_commands=lead,word=word,end_state=u,
                    interfaces=selected,segments=links,support=check,
                    depends_on_prior=bool(check['prior_cells'] or check['prior_direction']))
    return dict(status='verified_literal',cost_ns=check['ns'],start=start,entry=answer['entry'],
                entry_commands=lead,word=word,segments=links,control=steps,end_state=u,
                support=check,crossings=crossings,interfaces=selected,
                needs_prior=bool(check['prior_cells'] or check['prior_direction']),
                same_root=start==d.root,
                within_simulation_clock_if_started_now=d.end_ns+((check['ns']+TICK-1)//TICK)*TICK<=HORIZON)

