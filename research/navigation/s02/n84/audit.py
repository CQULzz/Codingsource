"""C73 current-page wire audit and comparison with a complete withdrawal/rebuild."""
from .access import wire,TICK,need
from .motion import advance,geometry,evidence,evaluate,classify_word
from ..n82.nav82 import _bad

def audit_packet(d,base,q):
    need(base['token']==d.token==q['token'] and base['start']==d.root
         and base['start_ns']==d.end_ns and base['end_ns']==d.end_ns+TICK,
         'unbound packet')
    parts=wire.pack(q['primitives'],tail_ns=(-q['cost_ns'])%TICK)[0]
    need(parts==tuple(base['parts']),'P56 packing disagreement')
    effective=wire.wire_parts(parts);s=d.root;segments=[]
    for typed,(t,a,b) in zip(parts,effective):
        pa=evidence(d,*geometry(d.origin,s,typed[1:]))
        actual=pa if typed[1:]==(a,b) else evidence(d,*geometry(d.origin,s,(a,b)))
        u=advance(s,(a,b));stop=evidence(d,*geometry(d.origin,u,(0.,0.)))
        if not (pa['ok'] and actual['ok'] and stop['ok']):
            return _bad('packet_rejected',token=d.token,requested=pa,effective=actual,stop=stop)
        segments.append(dict(until_ns=t,start=s,end=u,requested=typed[1:],effective=(a,b),
                             support_evidence=actual,stop=stop,
                             typed_difference=pa if typed[1:]!=(a,b) else None))
        s=u
    need(s==base['end'] and effective[-1][0]==TICK,'packet terminal drift')
    return dict(base,effective=effective,stop_verified=True,stop_cells=len(segments[-1]['stop']['body']),
                segments=segments,paid_ns=TICK,quote_cost_ns=q['cost_ns'],requires_new_page=True,
                remaining_motion_ns=max(0,q['cost_ns']-TICK),source_kind=d.kind,mode=d.ref['mode'],
                offline_only=d.kind=='offline_strict_cpu',issued=False,authorized=False)

def diff(valid_now,proposed):
    """Compare on exactly the same registered old motion IDs. No graph-wide claim."""
    need(type(proposed) is dict and set(valid_now)==set(proposed) and
         all(type(x) is bool for x in (*valid_now.values(),*proposed.values())),'comparison scope')
    return dict(incorrectly_open=sorted(k for k,v in proposed.items() if v and not valid_now[k]),
                incorrectly_closed=sorted(k for k,v in proposed.items() if not v and valid_now[k]),
                compared=len(valid_now),issued=False,authorized=False)

def register(row,registry):
    if row.get('ok') and 'primitives' in row:
        key=(row['token'],row['id'])
        # Immutable values, not references to mutable proposal fields.
        registry[key]=(tuple(row['start']),tuple((a['ds_m'],a['dyaw_rad']) for a in row['primitives']),
                       tuple(row['end']),row['cost_ns'],row['support_evidence']['relies_on_prior'])
    return row

def reconsider(d,old):
    start,acts,end,price,prior=old
    ref=classify_word(d,start,acts)
    need(ref['end']==end,'old literal endpoint mismatch')
    return dict(ref,original_start=start,original_end=end,original_cost_ns=price,
                was_prior=prior,same_current_start=start==d.root,old_permission_retired=True,
                eligible_for_issue=False,terminal_audit=d.i==2,
                result_scope='old world geometry on current evidence only')

def snapshot(layer):
    """Persist only the old phase, footprint templates and cached outcomes.
    No references to the old Page, and no reuse of old authority.
    """
    return (layer.root,layer.zero,layer.ph,dict(layer.templates),
            tuple((key,value[0] is None) for key,value in layer.cache.items()))

def changes(old,now):
    need(set(old)==set(now),'retirement scope')
    return dict(revoked=[k for k in old if old[k] and not now[k]],
                reopened=[k for k in old if not old[k] and now[k]],
                unchanged=sum(old[k]==now[k] for k in old))

def audit_edges(d,snap,start,limit,proposed):
    """Absolute world keys on the retired chart, in original evaluation order.
    A gate is independent of incoming gear. This is NOT reattachment to the current root.
    """
    root,zero,ph,templates,rows=snap
    need(type(start) is int and 0<=start<=len(rows) and type(limit) is int and 1<=limit<=256,
         'audit slice')
    before={};now={};denials={};unknown=[]
    for key,previous in rows[start:start+limit]:
        i,j,h,c=key;b,r=templates[h,c]
        err,_,_=evaluate(d,d.end_ns,((i+x,j+y) for x,y in b),
                         ((i+x,j+y,k,z) for x,y,k,z in r))
        before[key]=previous;now[key]=err is None
        if err:
            denials[key]=err
            if err[0] not in ('veto','low'):unknown.append(key)
    end=start+len(now)
    return dict(previous_root=root,chart_zero=zero,phase_m=ph,previous=before,
                supported_now=now,denials=denials,missing_evidence=unknown,
                comparison=None if proposed is None else diff(now,proposed),
                **changes(before,now),start=start,next_start=end if end<len(rows) else None,
                cached_total=len(rows),scope='old chart physical gates only',
                terminal_audit=d.i==2,eligible_for_issue=False,issued=False,authorized=False)

