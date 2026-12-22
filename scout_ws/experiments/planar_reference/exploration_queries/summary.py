"""Read sealed tables, verify provenance and recompute statistics without search, ROS or new observations."""
from inputs_only import *
import argparse
import csv
import io
import itertools
import re

METHODS=('roadmap','driven_only','full_grid','direct_hybrid')
CLOCK=('cpu_ns','thread_ns','wall_ns')
COST=(*CLOCK,'requests','fresh','cache_hits','forced')
METER=('memo_keys_read','memo_positions_read','memo_hit_keys','memo_hit_positions',
       'memo_keys_inherited','inherited_positions','new_cache','not_admitted')
STAGES=('nominated','queried','verified','bootstrap_word','nominal_pass','policy_first','ticks_pass','service','single_eligible')
V=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
   (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
ANGLE=[math.atan2(b,a) for a,b in V]
HIST=WS/'evidence/exploration/tare_v31b_results/pair_path_ticks.json'
OUTCOME='bf2f98da2b1c69cfc683a799e46ace3af57c7faee06cf98418b565bc5ead2df2'
EXPECTED='d782353064a31f2e56c1d6da8c357253acd4b485e54d25cf71d2a3f904c19172'


def read(f):
    return json.loads(f.read_bytes())


def add(rows,keys=COST):
    result=dict.fromkeys(keys,0)
    for r in rows:
        for k in keys:result[k]+=r.get(k,0)
    if keys==COST:
        assert result['requests']==result['fresh']+result['cache_hits'] and result['forced']<=result['fresh']
    return result


def per(cost,n):
    return {k:v/n if n else None for k,v in cost.items()}


def independently_walk(root,word):
    """Independent odometer for the frozen, aligned 16-way drive and pure pivots."""
    x,y,h,g=root
    ns=0
    steps=1
    trace=[root]
    for c in word:
        assert c in 'FR+-'
        if c in 'FR':
            g=1 if c=='F' else -1
            a,b=V[h]
            x+=a*g
            y+=b*g
            dist=.04*math.hypot(a,b)
            steps+=math.ceil(dist/.06-1e-9)
            ns+=round(dist*1.e9)
        else:
            k=(h+(1 if c=='+' else -1))%16
            rad=abs(math.remainder(ANGLE[k]-ANGLE[h],math.tau))
            steps+=math.ceil(rad/.12-1e-9)
            ns+=round(rad*2/math.pi*1.e9)
            h=k
        trace.append([x,y,h,g])
    return trace,ns,steps


def mask(data,names,p):
    x,y=p[:2]
    key=[x//128,y//128]
    return key in names and bool(data[names.index(key),y%128,x%128])


def bounds(data,bit):
    """Post hoc only. No graph reconstruction, new search or change to any eligibility class."""
    poses=[]
    for (i,j),b in zip(data['driven'],bit):
        y,x=np.nonzero(b)
        if len(x):poses.append(np.stack((128*i+x,128*j+y),axis=1))
    centers=np.concatenate(poses+ [np.asarray([data['root'][:2]],dtype=np.int64)])
    out=[]
    for i,p in enumerate(data['ordered']):
        dx,dy=p[0]-data['root'][0],p[1]-data['root'][1]
        d2=dx*dx+dy*dy
        closest=int(((centers-np.array(p[:2]))**2).sum(axis=1).min())
        # 4 cm and 6 cm expressed in exact units of 2 cm. One acknowledgement.
        ticks=1+math.isqrt(4*d2)//3
        if (3*(ticks-1))**2<4*d2:ticks+=1
        out.append(dict(index=i,center_distance2_cells=d2,minimum_ticks_translation_and_ack=ticks,
                      nearest_driven_or_root_distance2_cells=closest,no_possible_driven_last_link=closest>40**2))
    return out


def verify_row(row,method,base,mask_data):
    ans=row['answer']
    goal=row['goal']
    assert goal[3] is None
    assert row['queried']==(row['lower_with_ack']<=15_000_000_000)
    if not row['queried']:
        assert ans['status']=='lower_time_budget' and not ans['ok'] and 'charge' not in row
        return
    c=row['charge']
    assert c['requests']==c['fresh']+c['cache_hits'] and c['fresh']==c['forced']+row['new_cache']
    assert row['memo_keys_read']==row['memo_keys_inherited']+row['new_cache']
    assert row['memo_positions_read']<=row['memo_keys_read']
    assert row['inherited_positions']<=row['memo_hit_positions']<=row['memo_hit_keys']<=c['cache_hits']
    if method in METHODS[2:]:
        assert c['requests']<=16384 and row['not_admitted']==int(ans['status']=='work_budget')
        if row['not_admitted']:assert c['requests']==16384
        assert row['search']['start']==base['root'] and row['search']['goal']==goal
        assert row['search']['requests']==c['requests']-2
    else:
        stat=ans['stats']
        assert stat['connected']<=12 and stat['hybrid_calls']<=1
        assert stat['astar_pops']<=600 and row['local_hybrid_pops']<=120
        assert row['not_admitted']==0
    if not ans['ok']:
        assert 'service' not in row and 'audit' not in row
        return
    assert ans['status']=='verified' and ans['start']==base['root']
    trace,ns,n=independently_walk(base['root'],ans['word'])
    assert trace[-1]==ans['end'] and trace[-1][:3]==goal[:3] and ans['ns']==ns
    assert c['forced']==len(ans['word'])+1
    s=row['service']
    assert not base['bridge']['actions'] and s['ingress_ticks']==0 and s['ticks_with_ack']==n
    assert s['nominal_with_ingress_ack']==s['nominal_with_ack']==ns+TICK
    a=row['audit']
    assert a['supported'] and a['replay']['ok'] and a['replay']['end']==ans['end']
    assert a['replay']['ns']==ns and a['replay']['margin']==ans['margin']
    assert a['validation_charge']['forced']>=len(ans['word'])+1
    assert a['validation_charge']['requests']==a['validation_charge']['forced']
    assert [u['pose'] for u in a['intermediate']]==ans['waypoints'][1:-1]
    start=0
    for u in a['intermediate']:
        p=u['pose']
        start=trace.index(p,start+1)
        assert u['driven']==mask(mask_data[0],base['driven'],p)
        assert u['direct']==mask(mask_data[1],base['addresses'],p)
        if method=='driven_only':assert u['driven']
    assert a['measured_undriven_intermediate']==sum(u['direct'] and not u['driven'] for u in a['intermediate'])
    assert s['nominal_pass']==(ns+TICK<=15_000_000_000) and s['ticks_pass']==(n<=150)
    assert s['policy_first']==(s['nominal_pass'] and a['bootstrap_ok'])
    assert s['service']==(s['policy_first'] and n<=150)
    assert s['single_eligible']==(s['service'] and s['path_count']>0)


def stage(q,k):
    if k=='nominated':return True
    if k=='queried':return q['queried']
    if k=='verified':return q['answer']['ok']
    if k=='bootstrap_word':return q.get('audit',{}).get('bootstrap_ok',False)
    return q.get('service',{}).get(k,False)


def disposition(q):
    if not q['answer']['ok']:return q['answer']['status']
    if not stage(q,'bootstrap_word'):return 'bootstrap_proof_mismatch'
    if not stage(q,'nominal_pass'):return 'nominal_time_budget'
    if not stage(q,'ticks_pass'):return 'control_ticks_budget'
    if not stage(q,'single_eligible'):return 'no_positive_gain'
    return 'single_eligible'


def cost_row(a,shared):
    rows=a['rows']
    qs=[q for q in rows if q['queried']]
    def subtotal(seq):return add(q['charge'] for q in seq)
    Q=subtotal(qs)
    full=add([shared,Q])
    npos=len({tuple(q['goal'][:2]) for q in rows})
    actual_pos=len({tuple(q['goal'][:2]) for q in qs})
    assert a['layer_entries']==a['setup']['initial_entries']+sum(q['new_cache'] for q in qs)
    if a['method'] in METHODS[2:]:
        left=200000
        for q in qs:
            assert q['search']['cap']==left
            left-=q['search']['pops']
        assert left>=0 and 200000-left==a['page_spent']
    stages={}
    for k in STAGES:
        keep=[q for q in rows if stage(q,k)]
        stages[k]=dict(poses=len(keep),positions=len({tuple(q['goal'][:2]) for q in keep}))
    reused=[q for q in qs if q.get('edges_inherited_on_route')]
    total_inherit_floor=sum(max(q['memo_keys_inherited']-a['setup']['initial_entries'],0) for q in qs)
    return dict(stages=stages,raw_status=dict(Counter(q['answer']['status'] for q in rows)),
        first_exclusion_or_service=dict(Counter(map(disposition,rows))),
        all_layer_denials=dict(sum((Counter(q['gate_refusals']) for q in qs),Counter())),
        expansion=dict(roadmap_pops=sum(q['answer']['stats']['astar_pops'] for q in qs) if a['method'] in METHODS[:2] else None,
                    local_hybrid_pops=sum(q['local_hybrid_pops'] for q in qs) if a['method'] in METHODS[:2] else None,
                    direct_pops=a['page_spent']),
        inherited_route_edges=sum(q['edges_inherited_on_route'] for q in reused),
        inheriting_queries=[q['index'] for q in reused],
        successful_via_untraveled_measured=[q['index'] for q in qs if q.get('audit',{}).get('measured_undriven_intermediate')],
        meter_sum=add(qs,METER),unique_inherited_from_earlier_queries_summed_lower_bound=total_inherit_floor,
        costs=dict(first=subtotal(qs[:1]),later=subtotal(qs[1:]),per_later=per(subtotal(qs[1:]),len(qs)-1),
                   solved=subtotal(q for q in qs if q['answer']['ok']),
                   failed=subtotal(q for q in qs if not q['answer']['ok']),Q=Q,MPQ=full,
                   validation=add(q['audit']['validation_charge'] for q in qs if q['answer']['ok']),
                   score_time=a['score_time'],setup_reconstruction=a['setup']['restore_after_deserialization'],
                   averages={k:{'denominator':n,'Q':per(Q,n),'MPQ':per(full,n),'MP':per(shared,n)}
                             for k,n in [('nominated',len(rows)),('queries',len(qs)),('nominated_xy',npos),('queried_xy',actual_pos)]}))


def matched(a,b):
    result={}
    A=a['rows'];B=b['rows']
    assert [q['goal'] for q in A]==[q['goal'] for q in B]
    for k in ('verified','single_eligible'):
        left={q['index'] for q in A if stage(q,k)}
        right={q['index'] for q in B if stage(q,k)}
        lxy={tuple(A[i]['goal'][:2]) for i in left}
        rxy={tuple(B[i]['goal'][:2]) for i in right}
        same=sorted(left&right)
        price=[A[i]['answer']['ns']-B[i]['answer']['ns'] for i in same]
        ticks=[A[i]['service']['ticks_with_ack']-B[i]['service']['ticks_with_ack'] for i in same]
        if b['method']=='full_grid':assert all(v>=0 for v in price)
        result[k]=dict(both=same,left_only=sorted(left-right),right_only=sorted(right-left),
            both_xy=sorted(lxy&rxy),left_only_xy=sorted(lxy-rxy),right_only_xy=sorted(rxy-lxy),
            left_minus_right_ns=price,left_minus_right_ticks=ticks,
            same_words=[i for i in same if A[i]['answer']['word']==B[i]['answer']['word']],
            different_final_gear=[i for i in same if A[i]['answer']['end'][3]!=B[i]['answer']['end'][3]],
            left_Q=add(A[i]['charge'] for i in same),right_Q=add(B[i]['charge'] for i in same))
    return result


def history(rows):
    old=[o for z in rows for o in z['old_arcs']]
    return dict(first=rows[0]['v'],last=rows[-1]['v'],count=len(rows),
                ingest=add(z['ingest'] for z in rows),refresh=add(z['refresh'] for z in rows),
                rechecked=len(old),valid=sum(o['valid'] for o in old),old_arcs=add(o['charge'] for o in old),
                cold_plan=add(z['plan'] for z in rows),follow_extra_layer=add((z['follow_charge'] for z in rows),COST[3:]),
                extra_cache_digest_within_cold_plan=add((b for z in rows for b in z['capture_overhead']),CLOCK),
                recorded_plan_ms=sum(z['original_plan_ms'] for z in rows),recorded_map_ms=sum(z['original_map_ms'] for z in rows))


def table_row(name,method,record,r,chosen):
    a=r['answer'];s=r.get('service',{});p=r.get('audit',{});charge=r.get('charge',{})
    idx=r['index']
    return dict(page=name,index=idx,method=method,root=str(record['root']),goal=json.dumps(r['goal']),
        same_target_as_original_choice=chosen==idx,issued_original=method=='roadmap' and chosen==idx,
        queried=r['queried'],lower_with_ack=r['lower_with_ack'],raw_status=a['status'],
        classification=disposition(r),causes=json.dumps(r.get('causes',[])),end=str(a.get('end','')),
        word_length=len(a['word']) if a['ok'] else None,word_sha256=sha(a['word'].encode()) if a['ok'] else None,
        nominal_ns=a.get('ns'),nominal_ack_ns=s.get('nominal_with_ack'),ticks_ack=s.get('ticks_with_ack'),
        views=s.get('path_count'),eligible=s.get('single_eligible'),margin=a.get('margin'),
        prior_checks=a.get('prior_checks'),body=p.get('body'),prior_only=p.get('prior_only'),
        unscored_readers=p.get('unscored_readers'),direct_undriven=p.get('direct_undriven'),
        intermediate_measured_undriven=p.get('measured_undriven_intermediate'),
        reused_edges=r.get('edges_inherited_on_route'),verified_first=str(p.get('first','')),
        **{k:charge.get(k) for k in COST},**{k:r.get(k) for k in METER},
        graph_pops=a.get('stats',{}).get('astar_pops') if method in METHODS[:2] else None,
        local_pops=r.get('local_hybrid_pops'),direct_pops=(r.get('search') or {}).get('pops'),
        validation_cpu_ns=p.get('validation_charge',{}).get('cpu_ns'),
        blocked_checks=json.dumps(r.get('gate_refusals',{}),sort_keys=True))


def sign(xs):
    return dict(count=len(xs),lower=sum(x<0 for x in xs),equal=xs.count(0),higher=sum(x>0 for x in xs),
                total=sum(xs),mean=sum(xs)/len(xs) if xs else None)


def aggregate(items):
    ans={}
    for m in METHODS:
        arms=[z['methods'][m] for z in items]
        stages={k:add((a['stages'][k] for a in arms),('poses','positions')) for k in STAGES}
        costs={k:add(a['costs'][k] for a in arms) for k in ('first','later','solved','failed','Q','MPQ','validation')}
        costs['score_time']=add((a['costs']['score_time'] for a in arms),CLOCK)
        costs['averages']={k:{'denominator':n,'Q':per(costs['Q'],n),'MPQ':per(costs['MPQ'],n)}
                           for k,n in [('nominated',stages['nominated']['poses']),('queries',stages['queried']['poses']),
                                       ('nominated_xy',stages['nominated']['positions']),('queried_xy',stages['queried']['positions'])]}
        ans[m]=dict(stages=stages,costs=costs,meter_sum=add((a['meter_sum'] for a in arms),METER),
            raw_status=dict(sum((Counter(a['raw_status']) for a in arms),Counter())),
            classification=dict(sum((Counter(a['first_exclusion_or_service']) for a in arms),Counter())),
            reused_edges=sum(a['inherited_route_edges'] for a in arms),reuse_count=sum(len(a['inheriting_queries']) for a in arms),
            via_measured_undriven=sum(len(a['successful_via_untraveled_measured']) for a in arms),
            min_cross_query_keys=sum(a['unique_inherited_from_earlier_queries_summed_lower_bound'] for a in arms))
    paired={}
    for key in items[0]['paired']:
        paired[key]={}
        for level in ('verified','single_eligible'):
            ps=[z['paired'][key][level] for z in items]
            paired[key][level]=dict(**{k:sum(len(p[k]) for p in ps) for k in ('both','left_only','right_only','both_xy','left_only_xy','right_only_xy','same_words','different_final_gear')},
                price_ns=sign([x for p in ps for x in p['left_minus_right_ns']]),
                ticks=sign([x for p in ps for x in p['left_minus_right_ticks']]),
                left_Q=add(p['left_Q'] for p in ps),right_Q=add(p['right_Q'] for p in ps))
    return dict(methods=ans,paired=paired,shared={k:add(z['common'][k] for z in items) for k in ('M','refresh','P','MP','original_follow')},
                follow_count=sum(z['common']['follow_count'] for z in items))


def reduce(cold,four):
    assert os.nice(0)>=15 and len(list(Path('/proc/self/task').iterdir()))==1
    pin(OUT/'REGISTERED.md',REGISTER)
    inp=json.loads(pin(OUT/'inputs.json',EXPECTED))
    for f,h in read(cold/'sources.json').items():pin(HERE/f,h)
    v=read(four/'verified.json')
    assert v['inputs']==EXPECTED and v['protocol']==REGISTER
    pin(HERE/'compare.py',v['script'])
    prefixes=json.loads(pin(cold/'verified.json',v['cold']))
    assert len(v['files'])==6
    for f,h in v['files'].items():pin(four/f,h)
    summary=dict(registration=REGISTER,inputs=EXPECTED,cold=cold.name,four=four.name,
        cold_sha256=v['cold'],four_sha256=sha((four/'verified.json').read_bytes()),
        sources={f:sha((HERE/f).read_bytes()) for f in ('inputs_only.py','common.py','cold.py','compare.py','summary.py')},
        scope='six fixed decision pages, historical prefixes, no alternative commands executed',
        cost_units='ns for process CPU, thread CPU and monotonic wall. Original recorded clocks in ms. T.ns is nominal only.',
        stage_rule='positions deduplicated per page per stage. Single eligible requires original approach, nominal, ticks with acknowledgement and positive path_count.',
        incomplete=['edge_budget','astar_budget','hybrid_budget','work_budget','candidate_budget','direct_budget'],
        unknown='Unqueried or truncated paths have no inferred price, control duration, or physical impossibility claim.',
        pages={},prefixes={},groups={},original_execution=[])
    flat=[]
    for ref in inp['cases']:
        tag=ref['case']
        loc=cold/tag
        info=prefixes[tag]
        assert read(loc/'verified.json')==info and info['chain']==ref['chain']==CASES[tag]['chain']
        assert (info['accepted'],info['callbacks'],info['approved_controls_checked'])==(ref['accepted_feedback'],ref['received_feedback'],ref['previous_executed'])
        frames=[json.loads(b) for b in pin(loc/'frames.jsonl',info['ledger']).splitlines()]
        assert [r['v'] for r in frames]==list(range(1,info['versions']+1))
        assert [r['v'] for r in frames if r['fresh']]==ref['fresh_in_prefix']
        assert sha(b''.join(row['replay_sha'].encode() for row in frames))==info['nav_sha256']
        h=sha256()
        w=sha256()
        for r in frames:
            h.update(canonical([r['v']*TICK,r['join']]))
            w.update(canonical([r['v'],r['wire_sha']]))
        assert h.hexdigest()==ref['bindings_sha256'] and w.hexdigest()==ref['navigation_cdr_sha256']
        summary['prefixes'][tag]=dict(**{k:v for k,v in info.items() if k!='pages'},
                source=ref['folder'],fresh=ref['fresh_in_prefix'],ht_odom_bindings_sha256=h.hexdigest(),
                wire_nav_sha256=w.hexdigest(),feedback_sha256=ref['feedback_sha256'],
                trajectory_sha256=ref['recorded_entities_sha256'],history=history(frames))
        assert len(info['pages'])==len(ref['pages'])
        pages=[]
        for meta,recorded in zip(info['pages'],ref['pages']):
            n=meta['v']
            name=f'{tag}_v{n}'
            rec=json.loads(pin(loc/meta['record'],meta['sha256']))
            file=four/(name+'.json')
            report=read(file)
            assert report['original']==meta['sha256'] and report['checks']['complete_original_match']
            assert rec['wire_sha']==recorded['nav_sha256'] and rec['chain']==recorded['chain']
            assert rec['root']==recorded['root'] and rec['study']['menu_sha256']==recorded['menu_sha256']
            assert rec['study']['evidence_sha256']==recorded['evidence_sha256'] and n==recorded['version']
            assert all(frames[n-1][k]==rec[k] for k in ('join','wire_sha','chain','control_preview','ingest','plan','batches','root'))
            assert not any(any(b['previous_edges'].values()) for b in rec['batches'])
            assert all(not b['ports'] for b in rec['batches'][:-1])
            menu=rec['batches'][-1]
            assert menu['ports']==recorded['final_batch'] and menu['bootstrap']==recorded['bootstrap']
            assert not rec['old_arcs'] and rec['bridge']['root']==rec['root']
            mp=meta['map']
            pin(loc/mp['name'],mp['sha256'])
            with np.load(loc/mp['name'],allow_pickle=False) as z:
                data=json.loads(z['spec'].tobytes())
                bits=z['driven'],z['direct']
            assert data['ordered']==menu['ports'] and data['root']==rec['root'] and data['evidence']==recorded['evidence_sha256']
            assert data['bridge']==rec['bridge'] and data['measured']==rec['measured']
            M=rec['ingest']
            P=add(b['charge'] for b in rec['batches'])
            MP=add([M,P])
            old=max([i for i in ref['fresh_in_prefix'] if i<n] or [0])
            first=add(q['charge'] for q in rec['first'])
            follow=add(q['charge'] for q in rec['follow'])
            assert len(rec['follow'])==recorded['actual_raw_trials']
            leftover={k:rec['plan'][k]-P[k]-first[k] for k in COST[3:]}
            assert leftover==dict(requests=1,cache_hits=1,forced=0,fresh=0),leftover
            common=dict(M=M,P=P,MP=MP,refresh=rec['refresh'],unallocated_plan_layer=leftover,
                original_plan=rec['plan'],original_first=first,original_follow=follow,
                follow_count=len(rec['follow']),follow_status=dict(Counter(r['answer']['status'] for r in rec['follow'])),
                capture_overhead=add(rec['capture_overhead'],CLOCK),recorded_map_ms=rec['original_map_ms'],
                recorded_plan_ms=rec['original_plan_ms'],history_since_previous_fresh_inclusive_of_this_page=history(frames[old:n]))
            arms=report['arms']
            assert set(arms)==set(METHODS)
            R=arms['roadmap']['rows']
            chosen=None
            selection=rec['original_choice']
            if selection:
                matches=[r for r in R if r['goal']==selection['goal']]
                assert len(matches)==1
                winner=matches[0]
                chosen=winner['index']
                assert winner['answer']['word']==rec['original_issued_word'] and winner['answer']['end']==selection['end']
                assert winner['service']['single_eligible'] and selection['continuation']=='none'
                assert winner['service']['ticks_with_ack']==selection['control_ticks']
                assert math.dist(winner['audit']['first'],rec['control_preview'])<1.e-11
            else:
                assert rec['status']=='no_verified_service' and not rec['original_issued_word']
                assert not any(stage(q,'single_eligible') for q in R)
            original=[r for r in R if r['queried']]
            assert [r['answer'] for r in original]==[r['answer'] for r in rec['first']]
            assert len(original)==len(rec['first'])
            for r,b in zip(original,rec['first']):
                assert all(r['charge'][k]==b['charge'][k] for k in COST[3:])
            audit_menu=selection['route_audit']['menu'] if selection else rec['study']['denied_menu']
            assert sha(canonical(audit_menu))==recorded['menu_sha256']
            assert [r['goal'] for r in R]==audit_menu['ports']
            assert [[r['answer']['end'],r['answer']['word'],r['answer']['margin'],r['service']['ticks_with_ack'],r['service']['path_count']]
                    for r in R if stage(r,'policy_first')]==audit_menu['first']
            output=dict(case=tag,v=n,join=rec['join'],root=rec['root'],measured=rec['measured'],ingress=rec['bridge'],
                        evidence=data['evidence'],menu_sha256=recorded['menu_sha256'],batch_sizes=[len(b['ports']) for b in rec['batches']],
                        initial_cache_sha256=menu['input_cache_sha'],initial_cache_keys=menu['entries'],
                        pre_existing_edges=menu['previous_edges'],bootstrap=menu['bootstrap'],original_choice_index=chosen,
                        original_failures=recorded['original_search_failures'],original_status=rec['status'],
                        source_record_sha256=meta['sha256'],comparison_sha256=v['files'][file.name],common=common,methods={},paired={})
            output['posthoc_necessary_conditions']=bounds(data,bits[0])
            for method in METHODS:
                a=arms[method]
                assert a['method']==method and a['root']==rec['root'] and a['evidence']==data['evidence']
                assert a['setup']['initial_cache']==menu['input_cache_sha'] and a['setup']['initial_entries']==menu['entries']
                assert [q['goal'] for q in a['rows']]==menu['ports']
                for idx,r in enumerate(a['rows']):
                    assert idx==r['index']
                    verify_row(r,method,data,bits)
                    tests=output['posthoc_necessary_conditions'][idx]
                    if r['answer']['ok']:
                        assert r['service']['ticks_with_ack']>=tests['minimum_ticks_translation_and_ack']
                        if method=='driven_only':assert not tests['no_possible_driven_last_link']
                    row=table_row(name,method,rec,r,chosen)
                    row.update(ticks_lower_bound_posthoc=tests['minimum_ticks_translation_and_ack'],
                               nearest_driven_or_root_d2_cells=tests['nearest_driven_or_root_distance2_cells'])
                    row['source']=four.name+'/'+file.name
                    flat.append(row)
                output['methods'][method]=cost_row(a,MP)
            for a,b in itertools.combinations(METHODS,2):
                output['paired'][a+'__'+b]=matched(arms[a],arms[b])
            output['lost_in_ablation']=[]
            for i in output['paired']['roadmap__driven_only']['verified']['left_only']:
                q=R[i]
                output['lost_in_ablation'].append(dict(index=i,goal=q['goal'],eligible=stage(q,'single_eligible'),
                    measured_undriven=[t['pose'] for t in q['audit']['intermediate'] if t['direct'] and not t['driven']],
                    driven_status=arms['driven_only']['rows'][i]['answer']['status']))
            pages.append(output)
            summary['pages'][name]=output
        summary['groups'][tag]=aggregate(pages)
    summary['groups']['descriptive_sums']=aggregate(list(summary['pages'].values()))
    # Only after the comparison files are sealed, extract the final arm's already audited outcomes.
    hist=json.loads(pin(HIST,OUTCOME))['arms']['pair_path_ticks']
    seq=CASES['indoor391']['targets']
    assert hist['frozen_arm_verified'] and hist['controls']['arrival_readbacks']==seq[1:]
    assert hist['scout']['arrival_count']==4 and hist['scout']['assigned_legs']==5
    assert hist['executed_intervals']==390 and hist['unexecuted_terminal_version']==391
    summary['original_execution_source']=dict(file=str(HIST.relative_to(WS)),sha256=OUTCOME,
        observations=hist['observations'],executed_intervals=hist['executed_intervals'],
        arrivals=hist['controls']['arrival_readbacks'],terminal_unexecuted=hist['unexecuted_terminal_version'])
    for i,n in enumerate(seq):
        name='indoor391_v'+str(n)
        chosen=summary['pages'][name]['original_choice_index']
        row=next(r for r in flat if r['page']==name and r['index']==chosen and r['issued_original'])
        end=seq[i+1] if i<len(seq)-1 else hist['unexecuted_terminal_version']
        actual=end-n
        complete=end in hist['controls']['arrival_readbacks']
        summary['original_execution'].append(dict(page=name,index=chosen,goal=json.loads(row['goal']),
            ticks_predicted=row['ticks_ack'],recorded_intervals=actual,arrival=end if complete else None,
            right_censored=not complete,delta_to_prediction=actual-row['ticks_ack'] if complete else None))
    assert len(flat)==176 and sum(q['queried'] for q in flat)==160
    assert not any(k.split('.')[0] in ('scout_navigation','scout_exploration','rclpy','launch','cupy','torch') for k in sys.modules)
    stream=io.StringIO()
    writer=csv.DictWriter(stream,fieldnames=list(flat[0]),lineterminator='\n')
    writer.writeheader()
    writer.writerows(flat)
    return summary,stream.getvalue().encode()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--cold',default='cold_01')
    parser.add_argument('--four',default='four_01')
    group=parser.add_mutually_exclusive_group()
    group.add_argument('--emit',action='store_true')
    group.add_argument('--check',action='store_true')
    args=parser.parse_args()
    assert re.fullmatch('cold_[0-9]+',args.cold) and re.fullmatch('four_[0-9]+',args.four)
    result,csvdata=reduce(OUT/args.cold,OUT/args.four)
    rendered={'summary.json':(json.dumps(result,sort_keys=True,indent=1,allow_nan=False)+'\n').encode(),'queries.csv':csvdata}
    if args.emit or args.check:
        assert (args.cold,args.four)==('cold_01','four_01')
        for f,b in rendered.items():
            if args.emit:
                with (OUT/f).open('xb') as stream:stream.write(b)
            else:assert b==(OUT/f).read_bytes(),f
            print(f,sha(b))
    else:
        for t,g in result['groups'].items():
            print(t)
            for k,a in g['methods'].items():
                print(k,a['classification'],'requests',a['costs']['Q']['requests'])
