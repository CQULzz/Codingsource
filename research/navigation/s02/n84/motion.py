"""C73 sweep and gate semantics for every consumer. Reuse unmodified N82 kinematics."""
from ..n82.motion import (T,S,TICK,angle,pose,hits,advance,time_ns,name,rotations,direct,
                          tile,phase,chart_atoms,geometry,next_state,need)
from .access import centre

VALID=('direct','prior_only')
PASS=('input_pass','prior_direction')

def evidence(d,body,keys):
    body=set(body);keys=sorted(set(keys));support=set(body)
    for k in keys:
        support.add(centre(k));support.add(k[:2])
    layers={s:[] for s in ('veto','unknown','outside','prior_only','direct')}
    for xy in sorted(support):layers[d.source(xy)].append(xy)
    groups={};scored=[];gaps=[]
    for key in keys:
        tag,val=d.read(key)
        groups.setdefault(tag,[]).append(key)
        if val is not None:
            scored.append((key,val))
            if tag=='input_pass':gaps.append(val-key[3]/100)
    low=sorted(groups.get('input_low',[])+groups.get('latched_low',[]))
    waiting=sorted(k for reason,rows in groups.items() if reason not in
                   (*PASS,'input_low','latched_low','veto') for k in rows)
    bad='veto' if layers['veto'] else 'low' if low else 'outside' if layers['outside'] else (
        'support' if layers['unknown'] else 'unresolved' if waiting else None)
    return dict(ok=bad is None,reason=bad or 'pass',body=sorted(body),keys=keys,**layers,
                groups=groups,low=low,missing_keys=waiting,scored=scored,
                prior_direction=groups.get('prior_direction',[]),margin=min(gaps,default=None),
                relies_on_prior=bool(layers['prior_only'] or groups.get('prior_direction')),
                issued=False,authorized=False)

def evaluate(d,now,body,keys):
    """Hot path. Zero is a tie rank for absent risk information, never a terrain score."""
    need(now==d.end_ns,'expired local clock')
    first=None;low=None;missing=[];m=None;prior=False
    for q in body:
        s=d.source(q)
        if s=='veto':return ('veto',q),None,()
        if s not in VALID and first is None:first=('outside' if s=='outside' else 'support',q)
    # Evaluate the actual directional gates even when another dependency is missing.
    for key in sorted(keys):
        tag,z=d.read(key)
        if tag=='veto':return ('veto',key),None,()
        if tag in ('input_low','latched_low'):
            if low is None:low=('low',key,tag,z)
        elif tag=='input_pass':
            gap=z-key[3]/100
            m=gap if m is None else min(m,gap)
        elif tag=='prior_direction':prior=True
        else:
            missing.append(key)
            if first is None:first=(tag,key)
    if low or first:return low or first,None,tuple(missing)
    return None,0. if prior or m is None else m,()

def play(page,now,start,actions,*,detail=False):
    need(now==page.end_ns,'expired replay')
    s=start;dt=0;trace=[];foot=set();read=set();gap=None
    for ii,cmd in enumerate(actions or ((0.,0.),)):
        dur=time_ns(cmd) if actions else 0
        need(abs(cmd[0])<=16.,'segment out of range')
        body,keys=geometry(page.origin,s,cmd)
        bad,rank,req=evaluate(page,now,body,keys)
        if bad:
            return dict(ok=False,reason=bad[0],at=s,index=ii,detail=bad,requested=req,
                        failure=evidence(page,body,keys) if detail else None)
        u=advance(s,cmd) if actions else s
        if detail:
            support=evidence(page,body,keys)
            need(support['ok'],'full sweep vs edge mismatch')
            if actions:
                trace.append(dict(cmd=name(cmd),ds_m=cmd[0],dyaw_rad=cmd[1],start=s,end=u,
                                  dt_ns=dur,start_ns=dt,end_ns=dt+dur,margin=support['margin'],
                                  keys=sorted(keys),support_evidence=support))
            foot.update(body);read.update(keys)
        gap=rank if gap is None else min(gap,rank)
        s=u;dt+=dur
    proof=evidence(page,foot,read) if detail else None
    return dict(ok=True,end=s,cost_ns=dt,margin=proof['margin'] if detail else None,
                tie_rank=gap,primitives=trace,keys=sorted(read),body=sorted(foot),
                support_evidence=proof)

def classify_word(d,start,actions):
    """Audit every old world segment even after first rejection. No authority."""
    rows=[];s=start
    for step,a in enumerate(actions or ((0.,0.),)):
        if actions:time_ns(a)
        need(abs(a[0])<=16.,'out of range')
        e=evidence(d,*geometry(d.origin,s,a));end=advance(s,a) if actions else s
        rows.append(dict(index=step,start=s,end=end,action=a,evidence=e));s=end
    bad=[v['index'] for v in rows if not v['evidence']['ok']]
    return dict(admitted=not bad,failed_indices=bad,segments=rows,end=s,
                issued=False,authorized=False)

