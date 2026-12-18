"""N89, C77 offline field projection. No imports from the stack or authority."""
from fractions import Fraction
from math import isfinite
from collections import Counter, defaultdict

T = 100_000_000
LIMIT = 30_000_000_000
OFF = ((12,0),(9,9),(0,12),(-9,9),(-12,0),(-9,-9),(0,-12),(9,-9))


def need(ok, why):
    if not ok:
        raise ValueError(why)


def pose(p):
    need(len(p)==4 and all(type(x) in (float,int) and isfinite(x) for x in p[:3])
         and type(p[3]) is int and p[3] in (-1,0,1), 'pose/gear')
    return tuple(p)


def parts(seq):
    out = []
    t0 = 0
    for t,d,a in seq:
        need(type(t) is int and t0<t<=T and not (d and a)
             and all(type(v) in (int,float) and isfinite(v) for v in (d,a)), 'wire')
        out.append((t,d,a))
        t0 = t
    need(t0==T, 'packet length')
    return tuple(out)


def profile(seq):
    """Exact rational rate, diagnostic only. Never changes the actual packet."""
    out = []
    prev = 0
    for t,d,a in parts(seq):
        v = (Fraction(d)/(t-prev), Fraction(a)/(t-prev))
        if out and out[-1][1]==v:
            out.pop()
        out.append((t,v))
        prev = t
    return out


def cells(seq, n=2):
    s = set(map(tuple,seq))
    need(len(s)==len(seq) and all(len(q)==n and all(type(x) is int for x in q)
         and (n==2 or (0<=q[2]<8 and q[3] in (50,65))) for q in s), 'cell/key')
    return s


def delta(old, current, added):
    for keys in (old,current):
        need(all(g!=50 or (x,y,h,65) in keys for x,y,h,g in keys), 'risk nesting')
    need(old<=current and current-old==added, 'risk lineage')
    return added


def clock(received, published, started, done, expiry):
    need(all(type(x) is int for x in (received,published,started,done,expiry))
         and 0<received<=published<=started<=done<expiry<=received+LIMIT,
         'decision expiry')


def evidence(e, d, a):
    need(e['ok'] is True and not any(e[k] for k in
         ('unknown','outside','veto','low','missing_keys')), 'old evidence gap')
    b = cells(e['body'])
    r = cells(e['keys'],4)
    need(b and not (d and a) and {q[-1] for q in r}==
         ({50} if d else {65} if a else set()), 'wrong primitive gate')
    support = b.copy()
    for x,y,h,_ in r:
        i,j = OFF[h]
        support.update(((x,y),(x-i,y-j)))
    prior, direct = cells(e['prior_only']), cells(e['direct'])
    pd = cells(e['prior_direction'],4)
    groups = e['groups']
    need(not (prior & direct) and prior | direct == support and
         set(groups)<={'input_pass','prior_direction'} and
         pd==cells(groups.get('prior_direction',[]),4) and pd<=r and
         r-pd==cells(groups.get('input_pass',[]),4), 'incomplete evidence')
    return dict(body=sorted(b), support=sorted(support), keys=sorted(r),
                prior_only=sorted(prior), prior_direction=sorted(pd))


def _packet(packet, route, token, epoch, quote):
    need(packet['ok'] is True and packet['token']==token and packet['id']==quote['id']
         and packet['stop_verified'] is True and packet['requires_new_page'] is True
         and packet['start_ns']==epoch and packet['end_ns']==epoch+T
         and packet['irrevocable_ns']==packet['paid_ns']==T
         and packet['tail_hold_ns']==route['pad_ns'] and packet['quote_cost_ns']==quote['cost_ns']
         and pose(packet['start'])==pose(route['start'])==pose(quote['start'])
         and pose(packet['end'])==pose(route['end']), 'cut binding')
    typed, wire = parts(packet['parts']), parts(packet['effective'])
    need(typed==parts(route['parts']) and wire==parts(route['effective']), 'cut control')
    p = pose(packet['start'])
    audit = []
    for f,raw,act in zip(packet['segments'],typed,wire,strict=True):
        need(p==pose(f['start']) and f['until_ns']==raw[0]==act[0] and
             tuple(f['requested'])==raw[1:] and tuple(f['effective'])==act[1:], 'cut trace')
        p = pose(f['end'])
        need((raw!=act)==(f['typed_difference'] is not None), 'typed audit')
        audit.append(dict(until_ns=raw[0], start=f['start'], end=p,
            requested=evidence(f['typed_difference'],*raw[1:]) if raw!=act else None,
            effective=evidence(f['support_evidence'],*act[1:]), stop=evidence(f['stop'],0,0)))
    need(p==pose(route['end']), 'cut end')
    return audit


def _decision(d, r):
    now = r['end_ns']
    m = d['menu']['request']
    need(d['token']==r['token']==m['version'] and d['previous_stream']==r['stream']
         and d['previous_receipt']==r['receipt_sha256'] and d['i']==r['i']
         and pose(d['arrival_root'])==pose(r['root_end'])==pose(m['pose'])
         and now==m['now_ns'] and m['budget_ns']==3*T and r['navigation']['can_decide'] is True
         and r['root_stop']['ok'] is True, 'decision source')
    clock(r['received_mono_ns'],r['published_mono_ns'],d['started_mono_ns'],
          d['completed_mono_ns'],d['expires_mono_ns'])


def _binding(report):
    need(report['mode']=='O3' and report['source_kind']=='offline_strict_cpu'
         and report['unconfirmed'] is False and report['deadline_ns']==3*T, 'scope')
    rows, ds = report['receipts'], report['decisions']
    need(2<=len(rows)<=3 and 1<=len(ds)<=2, 'no settled seam')
    a,b = rows[:2]
    for j,r in enumerate((a,b)):
        nav = r['navigation']
        need(r['mode']=='O3' and r['run_id']==report['run_id']==nav['run_id']
             and r['i']==nav['i']==j and r['version']==nav['version']==j+1
             and r['start_ns']==j*T and r['end_ns']==nav['epoch_ns']==(j+1)*T
             and r['token']==nav['token'] and r['token'] and r['receipt_sha256'] and r['stream']
             and pose(r['root_end'])==pose(nav['root']) and
             tuple(r['physical_stop'])==pose(r['root_end'])[:3], 'receipt identity')
    d = ds[0]
    _decision(d,a)
    p,u = d['proposal'],d['reviewed']
    need(a['token']==b['parent']==p['parent']==u['parent']!=b['token']
         and b['navigation']['retired_previous'] is True and b['navigation']['cache_inherited'] is False
         and b['previous_stream']==a['stream']==u['stream']
         and b['proposal_sha256']==p['proposal_sha256'] and p['id']==d['menu']['choices']['rate']['id']
         and pose(b['start'])==pose(b['root'])==pose(a['root_end'])==pose(p['root'])
         and parts(b['parts'])==parts(p['parts'])==parts(u['packet'])
         and parts(b['effective'])==parts(u['effective']) and u['verified'] is True
         and b['submitted_mono_ns']==d['submitted_mono_ns'] and
         d['completed_mono_ns']<=b['released_mono_ns']<=b['submitted_mono_ns']<d['expires_mono_ns']
         and b['submitted_mono_ns']<b['received_mono_ns']<=b['published_mono_ns'], 'payment')
    risk = delta(cells(a['terrain']['direction_risks'],4), cells(b['terrain']['direction_risks'],4),
                 cells(b['navigation']['new_risk_keys'],4))
    need(risk==cells(b['terrain']['added_direction_risks'],4), 'direction delta')
    wall = cells(b['new_veto_world'])
    need(wall==cells(b['navigation']['new_veto_world']), 'hard delta')
    return a,b,d,wall,risk


def _current(ds,b):
    """Only already quoted exact packets. Absence never proves loss."""
    if len(ds)<2:
        return {}
    d = ds[1]
    _decision(d,b)
    need(d['previous_proposal']==b['proposal_sha256'] and b['navigation']['stop']['ok'] is True,
         'missing root stop or previous proposal')
    evidence(b['navigation']['stop']['support_evidence'],0,0)
    out = defaultdict(list)
    for i,z in enumerate(d['menu']['proof']):
        if z.get('eligible') is not True or len(z['route'])!=1:
            continue
        q,p = z['quote'],z['route'][0]
        need(q['token']==b['token']==z['review']['token'] and q['now_ns']==2*T and
             pose(p['start'])==pose(b['root_end']) and z['review']['ok'] is True, 'new start')
        trace = _packet(z['packet_check'],p,b['token'],2*T,q)
        out[parts(p['parts']),parts(p['effective']),pose(p['end'])].append(
            dict(row=i,id=z['id'],kind=z['kind'],token=b['token'],segments=trace))
    return out

def _tail(atoms, price, packet, cut):
    """Only exactly aligned literal atoms; no inferred subatom or pose snapping."""
    previous = 0
    p = pose(atoms[0]['start'])
    suffix = []
    cross = None
    for i,f in enumerate(atoms):
        t = f['end_ns']
        need(previous==f['start_ns'] and t-previous==f['dt_ns']>0
             and pose(f['start'])==p and type(t) is int, 'primitive chain')
        if previous<T<t:
            cross = i
        if previous>=T:
            suffix.append((i,f))
        p = pose(f['end'])
        previous = t
    need(previous==price and T<price<=2*T, 'motion price')
    if cross is not None:
        return dict(gap='split_atom', index=cross, offset_ns=T-atoms[cross]['start_ns'])
    if pose(suffix[0][1]['start'])!=cut or p!=pose(packet['end']):
        return dict(gap='integrated_seam_or_end')
    pieces = [(f['end_ns']-T,f['ds_m'],f['dyaw_rad']) for _,f in suffix]
    if price<2*T:
        pieces.append((T,0.,0.))
    if tuple(pieces)!=parts(packet['parts']) or tuple(pieces)!=parts(packet['effective']):
        return dict(gap='residual_wire_resegmented_or_rounded')
    return dict(gap=None, atoms=[dict(index=i,until_ns=f['end_ns']-T,
        start=f['start'],end=f['end'],motion=(f['ds_m'],f['dyaw_rad']),
        evidence=evidence(f['support_evidence'],f['ds_m'],f['dyaw_rad'])) for i,f in suffix])


def impacts(e,wall,risk,withdrawn,evaluated):
    """All simultaneous negative observations. No positive inference by complement."""
    hard = set(e['support']) & wall
    low = set(e['keys']) & risk
    return dict(hard=sorted(hard), low=sorted(low),
        withdrew_not_veto=sorted((set(e['support']) & withdrawn) - wall),
        not_evaluated_here=sorted(k for k in e['keys'] if k[:2] not in evaluated and k not in low),
        hit=bool(hard or low))


def _word(z,a,b,service,current,change):
    q = z['quote']
    r,t = z['route']
    root = pose(a['root_end'])
    cut = pose(b['root_end'])
    need(q['ok'] is True and q['token']==a['token']==z['review']['token']
         and z['review']['ok'] is True and z['review']['proof']['primitives']==q['primitives']
         and pose(q['start'])==root==pose(q['primitives'][0]['start'])
         and q['now_ns']==T and q['end_ns']==T+q['cost_ns'] and q['whole_paid_ns']==2*T
         and r['pad_ns']==0 and t['pad_ns']==2*T-q['cost_ns']
         and t['future_only'] is True and pose(z['goal'])==pose(t['end']), 'whole binding')
    out = dict(offer=z['id'],quote_id=q['id'],service=service,end=pose(t['end']),
               motion_ns=q['cost_ns'],paid_ns=2*T,tail_ns=q['cost_ns']-T,
               same_profile=profile(r['effective'])==profile(b['effective']),
               same_parts=parts(r['parts'])==parts(b['parts']),
               same_effective=parts(r['effective'])==parts(b['effective']),
               same_cut=pose(r['end'])==pose(t['start'])==cut,
               tail_requested=parts(t['parts']),tail_effective=parts(t['effective']),
               status='unidentified')
    if not (out['same_parts'] and out['same_effective']):
        return dict(out,reason='different_paid_packet')
    if not out['same_cut']:
        return dict(out,reason='different_reported_cut')
    packet = _packet(z['packet_check'],r,a['token'],T,q)
    stop = packet[-1]['stop']
    if b['navigation']['stop']['ok'] is True:
        now = evidence(b['navigation']['stop']['support_evidence'],0,0)
        need(now['body']==stop['body'], 'cut body changed')
    tail = _tail(q['primitives'],q['cost_ns'],t,cut)
    out.update(cut_stop=stop, cut_change=impacts(stop,*change), residual=tail)
    again = current.get((out['tail_requested'],out['tail_effective'],out['end']),[])
    out['same_new_packet'] = again
    if tail['gap']:
        return dict(out,reason=tail['gap'])
    for f in tail['atoms']:
        f['change'] = impacts(f['evidence'],*change)
    veto = out['cut_change']['hit'] or any(f['change']['hit'] for f in tail['atoms'])
    if veto and again:
        return dict(out,reason='contradictory_new_packet')
    if not current and not b['navigation']['can_decide']:
        return dict(out,reason='no_current_decision')
    return dict(out,reason='joint_change_hit' if veto else 'no_negative_certificate',
                status='conditional_veto' if veto else 'unidentified')


def _group(rows,service,end,ids):
    order = sorted(ids,key=lambda i:(rows[i]['motion_ns'],i))
    tiers = defaultdict(list)
    for i in order:
        tiers[rows[i]['motion_ns']].append(i)
    # A request alias or an alternative segmentation is not a different velocity history.
    def distinct(indices):
        return len({tuple(profile(rows[i]['tail_effective'])) for i in indices})
    return dict(service=service,end=end,paid_ties=ids,by_motion_price=order,
        distinct_rate_profiles=distinct(ids),
        motion_tiers=[dict(ns=k,rows=v,distinct_rate_profiles=distinct(v)) for k,v in tiers.items()],
        conditional_veto=[i for i in ids if rows[i]['status']=='conditional_veto'],
        unidentified=[i for i in ids if rows[i]['status']=='unidentified'],
        current_literal_matches=[i for i in ids if rows[i]['same_new_packet']])


def inspect(report):
    """Single externally validated and expanded C77 O3 arm. No route authorization."""
    base = dict(schema='N89.1',issued=False,authorized=False,complete_graph=False,
                executable=None, status='unidentified')
    try:
        a,b,d,wall,risk = _binding(report)
        ds = report['decisions']
        current = _current(ds,b)
        change = wall,risk,cells(b['withdrawn_support']),cells(b['terrain']['evaluated_xy'])
        menu = d['menu']['proof']
        sources = {z['source_index']:pose(z['quote']['end']) for z in menu
                   if z['connector']=='S' and z['quote']['ok'] is True}
        rows = []
        cohorts = defaultdict(list)
        for i,z in enumerate(menu):
            row = dict(row=i,source=z['source_index'],connector=z['connector'],
                       kind=z.get('kind'),reason=z['reason'],alias_of=z.get('alias_of'))
            rows.append(row)
            if z.get('kind')!='full' or z['eligible'] is not True:
                row['scope'] = ('alias' if 'alias_of' in z else
                                'stop_only' if z.get('kind')=='packet_stop' else 'not_offered')
                continue
            if len(z['route'])==1:
                row['scope']='ends_in_first_packet'
                continue
            row['scope']='two_packets'
            try:
                x = _word(z,a,b,sources[row['source']],current,change)
            except (ValueError,TypeError,IndexError,KeyError,OverflowError) as ex:
                row.update(status='unidentified',gap=str(ex))
                continue
            row.update(x)
            if not (x['same_cut'] and x['same_effective'] and x['same_parts']):
                continue
            if len(ds)<2:
                row.update(status='unidentified',reason='no_current_decision_clock')
            cohorts[x['service'],x['end']].append(i)
        groups = [_group(rows,s,e,ids) for (s,e),ids in cohorts.items()]
        return dict(base,run=report['run_id'],parent=a['token'],current=b['token'],
                    receipt=b['receipt_sha256'],paid_id=d['proposal']['id'],
                    cut=pose(b['root_end']),current_stop=b['navigation']['stop'],
                    scopes=dict(Counter(r['scope'] for r in rows)),rows=rows,groups=groups)
    except (ValueError,TypeError,IndexError,KeyError,OverflowError) as ex:
        return dict(base,gap=str(ex),rows=[],groups=[])

