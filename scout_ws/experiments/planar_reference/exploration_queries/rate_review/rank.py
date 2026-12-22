"""Offline rescoring of existing words only. A zero-layer-request guard is active."""
import csv
import io
from itertools import combinations,zip_longest
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from common import *

ROOT_OUT=OUT/'rate_review_01'
SHARE=OUT/'shared_astar_01'
CODE=Path(__file__).resolve()
METHOD=('roadmap','driven_only','full_grid','shared_astar','direct_hybrid')
R,D,G,A,H=METHOD
RATE='rate_path_ticks'
SCOPE='a67f4026fd60b3c49220af10439842eb2cc3791b30ef5fd01cd64bcdcb606ee0'
CLOCK=('cpu_ns','thread_ns','wall_ns')


def forbid(*args,**kwargs):
    raise AssertionError('This audit performs no search or motion gate queries')


def locks():
    safe()
    # The reconstruction helper only populates the current numeric fields.
    for x,k in [(E.Engine,'plan'),(Roadmap,'plan'),(direct.DirectSearch,'plan'),(policy,'decide'),
                (terrain.Layer,'check'),(terrain.Layer,'_check'),(terrain.Layer,'replay')]:
        setattr(x,k,forbid)
    pin(ROOT_OUT/'SCOPE.md',SCOPE)
    pin(HERE/'common.py','bd8393693644605916d746d8871877f8f6eed08ed4692d6977f6cfae33e80a42')
    pin(Path(PV.__file__),'c9c05ff091f1910a686626aefce9352cee4062847f5bbf1a1ac0b52c2f2191fe')
    for loc,h in [(OUT,'33b41fb2d1fb5f58b00924d3937129ea2fe6bd712a832aeacf05864c5b1871c3'),
                  (SHARE,'c58eb74cc76538aafa11da6d08c448ef255997dd2db2a94aaa306261921b8301')]:
        for line in pin(loc/'RESULTS.sha256',h).decode().splitlines():
            checksum,file=line.split('  ',1)
            if file in ('cold_01/verified.json','four_01/verified.json','solo_01/verified.json','summary.json','solo_01_audit.json'):
                pin(loc/file,checksum)


def admitted(q):return q.get('service',{}).get('policy_first',False)
def eligible(q):return q.get('service',{}).get('single_eligible',False)


def exclusion(q):
    if not q['answer']['ok']:return q['answer']['status']
    s=q['service']
    if not q['audit']['bootstrap_ok']:return 'bootstrap_proof_mismatch'
    if not s['nominal_pass']:return 'nominal_time_budget'
    if not s['ticks_pass']:return 'control_ticks_budget'
    if not s['single_eligible']:return 'no_positive_gain'
    return 'eligible'


def key(q):
    s=q['service']
    dt=s['ticks_with_ack']*TICK
    a=q['answer']
    return (-s['path_count']*1.e9/dt,dt,-a['margin'],tuple(a['end']),False)


def control_trace(root,word):
    """Unmodified word, frozen actuator increments. Not scene-under-feedback execution."""
    u=tuple(root)
    trace=[]
    for ix,c in enumerate(word):
        d,w=T.signed(u[2],c)
        steps=math.ceil(max(abs(d)/.06,abs(w)/.12)-1.e-9)
        for j in range(steps):
            def value(x,maximum):
                return math.copysign(min(maximum,max(0.,abs(x)-j*maximum)),x) if x else 0.
            trace.append((value(d,.06),value(w,.12),ix,c))
        u=T.next_state(u,c)
    trace.append((0.,0.,len(word),'ack'))
    return trace


def close(a,b):
    return math.dist(a,b)<1.e-11


def packwinner(q):
    if q is None:return None
    a=q['answer']
    s=q['service']
    return dict(index=q['index'],goal=q['goal'],end=a['end'],word=a['word'],first=q['audit']['first'],
          price_ns=a['ns'],nominal_ack_ns=s['nominal_with_ingress_ack'],ticks=s['ticks_with_ack'],
          predicted=s['path_count'],rate=-key(q)[0],margin=a['margin'],prior_checks=a['prior_checks'],
          gain_sha256=q['extra']['gain_sha256'],origin_count=q['extra']['origins'])


def difference(a,b,root):
    if a is None or b is None:
        return dict(comparable=False,left_empty=a is None,right_empty=b is None)
    x,y=packwinner(a),packwinner(b)
    first_diff=None
    left=control_trace(root,x['word'])
    right=control_trace(root,y['word'])
    for i,(u,v) in enumerate(zip_longest(left,right),1):
        if u is None or v is None or not close(u[:2],v[:2]):
            first_diff=dict(tick_1based=i,left=u,right=v)
            break
    assert close(x['first'],y['first'])==(first_diff is None or first_diff['tick_1based']>1)
    return dict(comparable=True,same_xy=x['end'][:2]==y['end'][:2],same_port=x['index']==y['index'],
        same_final_gear=x['end'][3]==y['end'][3],same_word=x['word']==y['word'],
        same_first=close(x['first'],y['first']),first_different_predicted_control=first_diff,
        same_gain_set=x['gain_sha256']==y['gain_sha256'],right_minus_left_ticks=y['ticks']-x['ticks'],
        right_minus_left_predicted=y['predicted']-x['predicted'],right_minus_left_rate=y['rate']-x['rate'])


def rescore(m,d,rows,station,allowed=None):
    shortlist=[q for q in rows if admitted(q) and (allowed is None or q['index'] in allowed)]
    plans=[]
    candidates=[]
    for q in shortlist:
        a=q['answer']
        u=tuple(a['end'])
        plans.append(dict(word=a['word'],end=u,margin=a['margin']))
        candidates.append(dict(end=u,goal=tuple(q['goal']),margin=a['margin'],ns=a['ns']+TICK,gain=len(station[u[:2]])))
    out=dict(policy=RATE,ports=list(map(tuple,d['ordered'])),proposals=[],failures=[],
             bootstrap=d['bootstrap'],candidates=candidates,budget_ns=15_000_000_000,sense_ns=TICK)
    before=clocks()
    winner=PV.evaluate(m,out,plans,station,[],bridge=d['bridge'],compare=False)
    elapsed=time_since(before)
    result=out['route_audit']
    assert result['attempted_pairs']==0 and result['evidence_sha256']==d['evidence']
    assert len(result['menu']['first'])==len(shortlist)
    for i,(end,word,margin,ticks,count) in enumerate(result['menu']['first']):
        q=shortlist[i]
        assert list(end)==q['answer']['end'] and word==q['answer']['word'] and margin==q['answer']['margin']
        assert (ticks,count)==(q['service']['ticks_with_ack'],q['service']['path_count'])
    indices=[q['index'] for q in sorted(filter(eligible,shortlist),key=key)]
    assert [shortlist[z[0]]['index'] for z in result['ordered']]==indices
    assert all(z[1] is None and z[4] is None for z in result['ordered'])
    chosen=None if winner==-1 else shortlist[winner]
    assert (chosen is None)==(not indices)
    if chosen is not None:
        assert chosen['index']==indices[0] and result['ranking'][RATE]['score']==-key(chosen)[0]
    return dict(admitted_indices=[q['index'] for q in shortlist],ranked=indices,winner=packwinner(chosen),
                frozen_rate_choice=result['ranking'][RATE],time=elapsed,ray_origins=result['ray_origins'])


def check_words(m,d,arms):
    info={}
    sampled={}
    all_origins=set()
    ingress,enter,nominal=PV.ingress(d['bridge'],m.root)
    assert not ingress and not nominal and not d['bridge']['actions']
    for method,arm in arms.items():
        assert tuple(arm['root'])==m.root and arm['evidence']==d['evidence']
        assert arm['setup']['initial_cache']==d['cache_sha']
        assert [q['goal'] for q in arm['rows']]==d['ordered']
        for idx,q in enumerate(arm['rows']):
            assert idx==q['index'] and q['goal'][3] is None
            if not q['answer']['ok']:continue
            a=q['answer']
            end,ticks,pts=PV.samples(m.root,a['word'])
            assert list(end)==a['end'] and ticks==q['service']['ticks_with_ack']
            pts=(pts|enter)-{m.root[:2]}
            all_origins.update(pts)
            points,_=E.render_route(d['bridge'],dict(word=a['word'],start=m.root,end=end))
            first=motion(d['measured'][:3],points)
            assert close(first,q['audit']['first'])
            trace=control_trace(m.root,a['word'])
            assert len(trace)==ticks and close(first,trace[0][:2])
            sampled[method,idx]=pts
    if d['bootstrap']:all_origins.add(m.root[:2])
    table=PV.views(m,all_origins)
    remove=table[m.root[:2]] if d['bootstrap'] else frozenset()
    for (method,i),pts in sampled.items():
        q=arms[method]['rows'][i]
        gain=PV.union(table,pts)-remove
        assert len(gain)==q['service']['path_count']
        q['extra']=dict(gain_sha256=digest(sorted(gain)),origins=len(pts))
    return dict(verified_words=len(sampled),distinct_view_origins=len(all_origins),root_deduction=len(remove))


def original_compare(rec,arm,rank):
    if rec['original_choice'] is None:
        assert not rank['ranked'] and rec['study']['denied_ranking']==[] and rec['original_issued_word']==''
        return dict(issued=False,original_rate_equal=True,execution=None,control_preview=rec['control_preview'])
    o=rec['original_choice']
    x=rank['winner']
    assert digest(rank['frozen_rate_choice'])==digest(o['route_audit']['ranking'][RATE])
    assert o['route_audit']['attempted_pairs']==len(rec['follow'])
    exact=(o['goal']==x['goal'] and o['end']==x['end'] and rec['original_issued_word']==x['word']
           and close(rec['control_preview'],x['first']))
    return dict(issued=True,original_rate_equal=exact,original_goal=o['goal'],end=o['end'],
        decision_word=rec['original_issued_word'],first_preview=rec['control_preview'],selected_continuation=o['continuation'],
        raw_probes=len(rec['follow']),verified_probes=sum(t['answer']['ok'] for t in rec['follow']),
        original_rate_record_matches=True,compact_choice_index=o['index'],original_port_index=x['index'] if exact else None)


def comparison(a,b,ia,ib,root):
    def best(rows,indices):
        return min((rows[i] for i in sorted(indices)),key=key) if indices else None
    common=ia&ib
    u,v=best(a,ia),best(b,ib)
    x,y=best(a,common),best(b,common)
    return dict(left_only=sorted(ia-ib),right_only=sorted(ib-ia),joint=sorted(common),
        left_winner=u['index'] if u else None,right_winner=v['index'] if v else None,
        within_left=x['index'] if x else None,within_right=y['index'] if y else None,
        left_loses_winner=bool(u and u['index'] not in common),right_loses_winner=bool(v and v['index'] not in common),
        full=difference(u,v,root),intersection=difference(x,y,root))


def page(name,m,d,arms,rec,pre,shared):
    t=clocks()
    check=check_words(m,d,arms)
    # Endpoint scalar sets only fill frozen evaluate()'s station field. Path scoring
    # uses PV.views along the word, including the original root deduction.
    root_view=policy.frontier(m,m.root[:2]) if d['bootstrap'] else frozenset()
    station={tuple(p[:2]):policy.frontier(m,tuple(p[:2]))-root_view for p in d['ordered']}
    audit=time_since(t)
    assert all(station.values())
    rows={k:a['rows'] for k,a in arms.items()}
    eligible_sets={k:{q['index'] for q in seq if eligible(q)} for k,seq in rows.items()}
    common=set.intersection(*eligible_sets.values())
    table={}
    for k in METHOD:
        seq=rows[k]
        full=rescore(m,d,seq,station)
        subset=rescore(m,d,seq,station,common) if common else None
        if subset:assert sorted(subset['ranked'])==sorted(common)
        pre_cost=(shared['first'] if k==A else pre['methods'])[k]['costs']
        qcost=pre_cost['Q']
        totals=total([pre['common']['MP'],qcost,full['time']])
        table[k]=dict(full=full,common=subset,query=qcost,common_MP=pre['common']['MP'],
                      MP_plus_Q_plus_rate=totals,original_validation=pre_cost['validation'])
    original=original_compare(rec,arms[R],table[R]['full'])
    combinations_report={}
    equal_price_variants=[]
    for i,j in combinations(METHOD,2):
        combinations_report[i+'__'+j]=comparison(rows[i],rows[j],eligible_sets[i],eligible_sets[j],m.root)
        for x,y in zip(rows[i],rows[j]):
            a,b=x['answer'],y['answer']
            if not (a['ok'] and b['ok'] and a['ns']==b['ns'] and a['word']!=b['word']):continue
            equal_price_variants.append(dict(left=i,right=j,index=x['index'],left_eligible=eligible(x),right_eligible=eligible(y),
                    same_gear=a['end'][3]==b['end'][3],left_ticks=x['service']['ticks_with_ack'],right_ticks=y['service']['ticks_with_ack'],
                    left_gain=x['service']['path_count'],right_gain=y['service']['path_count'],
                    same_gain_set=x['extra']['gain_sha256']==y['extra']['gain_sha256'],
                    left_won=bool(table[i]['full']['ranked'][:1]==[x['index']]),
                    right_won=bool(table[j]['full']['ranked'][:1]==[x['index']])))
    assert m.layer.requests==0 and not m.layer.cache and PV.evidence_digest(m)==d['evidence']
    return dict(name=name,root=m.root,measured=d['measured'],ingress=d['bridge'],ordered=d['ordered'],
        terrain_sha=d['evidence'],input_cache_sha=d['cache_sha'],source_menu_sha=rec['study']['menu_sha256'],
        ht_odom=rec['join'],common_indices=sorted(common),original=original,methods=table,pairs=combinations_report,
        audit=check,audit_time=audit,different_words_same_price=equal_price_variants,
        layer_requests=m.layer.requests,control_history_checked_through_previous=rec['v']-1)


def flatten(name,method,q,p):
    a=q['answer'];v=q.get('service',{});f=p['methods'][method]
    idx=q['index']
    def rank(s):
        r=f[s]
        return r['ranked'].index(idx)+1 if r and idx in r['ranked'] else None
    return dict(page=name,method=method,port_index=idx,goal=json.dumps(q['goal']),queried=q['queried'],
        price_ns=a.get('ns'),end=json.dumps(a.get('end')),status=exclusion(q),path_gain=v.get('path_count'),
        gain_sha=q.get('extra',{}).get('gain_sha256'),origins=q.get('extra',{}).get('origins'),
        ticks_with_ack=v.get('ticks_with_ack'),control_rate=-key(q)[0] if eligible(q) else None,
        rank=rank('full'),common_eligible=idx in p['common_indices'],common_rank=rank('common'),
        first=json.dumps(q.get('audit',{}).get('first')),word=a.get('word'),margin=a.get('margin'),
        prior_checks=a.get('prior_checks'),query_cpu_ns=q.get('charge',{}).get('cpu_ns'),
        score_scope='original_map_frozen_single_station_only')


def run():
    locks()
    compare4=read(OUT/'four_01/verified.json')
    shared=read(SHARE/'solo_01/verified.json')
    cold=read(OUT/'cold_01/verified.json')
    pre=read(OUT/'summary.json');more=read(SHARE/'summary.json')
    proof=read(SHARE/'solo_01_audit.json')
    out=dict(protocol=SCOPE,code=sha(CODE.read_bytes()),
        rate_sha=sha(Path(PV.__file__).read_bytes()),first_sha=sha((OUT/'four_01/verified.json').read_bytes()),
        shared_sha=sha((SHARE/'solo_01/verified.json').read_bytes()),cold_sha=sha((OUT/'cold_01/verified.json').read_bytes()),
        order=METHOD,pages={},first_difference={},cases={},new_searches=0,new_layer_requests=0,
        cost='ns for process/thread/monotonic. Original Q and common M/P. Pure frozen evaluate() charged separately.',
        scope='fixed original pages, predictions; original pair outcomes only; no successor transfer or new control')
    flat=[]
    for tag,spec in CASES.items():
        previous=[]
        for source in cold[tag]['pages']:
            n=source['v']
            name=tag+'_v'+str(n)
            file=name+'.json'
            loc=OUT/'cold_01'/tag
            rec=json.loads(pin(loc/source['record'],source['sha256']))
            path=loc/source['map']['name']
            pin(path,source['map']['sha256'])
            arms=json.loads(pin(OUT/'four_01'/file,compare4['files'][file]))['arms']
            arms.update(json.loads(pin(SHARE/'solo_01'/file,shared['files'][file]))['arms'])
            assert set(arms)==set(METHOD)
            for fact in proof['evidence'][name]['rows']:
                assert fact['independently_proved_and_replayed']==arms[A]['rows'][fact['index']]['answer']['ok']
            m,d,_=restore(path)
            assert d['bridge']['root']==list(m.root)
            d['bridge']['root']=m.root
            p=page(name,m,d,arms,rec,pre['pages'][name],more['pages'][name])
            out['pages'][name]=p
            previous.append(p)
            for method in METHOD:
                flat.extend(flatten(name,method,q,p) for q in arms[method]['rows'])
        out['cases'][tag]={}
        for k in METHOD:
            records=[p['methods'][k] for p in previous]
            tt=dict(eligible=sum(len(r['full']['ranked']) for r in records),winners=sum(bool(r['full']['winner']) for r in records),
                scoring=total(r['full']['time'] for r in records),common_scoring=total(r['common']['time'] for r in records if r['common']),
                original_Q=total(r['query'] for r in records),original_MP_plus_Q_plus_score=total(r['MP_plus_Q_plus_rate'] for r in records))
            out['cases'][tag][k]=tt
            if k==R:continue
            first={}
            for p in previous:
                cmp=p['pairs'][R+'__'+k]['full']
                if not cmp['comparable']:
                    if cmp['left_empty']!=cmp['right_empty']:first.setdefault('withheld',p['name'])
                    continue
                for field in ('same_xy','same_port','same_final_gear','same_word','same_first'):
                    if not cmp[field]:first.setdefault(field.replace('same_','different_'),p['name'])
            out['first_difference'][tag+'__'+k]=first
    out['original_only']=pre['original_execution']
    assert len(flat)==220 and sum(r['queried'] for r in flat)==200
    assert len(out['pages'])==6
    safe()
    text=io.StringIO()
    w=csv.DictWriter(text,fieldnames=list(flat[0]),lineterminator='\n')
    w.writeheader()
    w.writerows(flat)
    return out,text.getvalue().encode()


def no_clocks(x):
    if isinstance(x,dict):return {k:no_clocks(v) for k,v in x.items() if k not in CLOCK}
    if isinstance(x,(list,tuple)):return [no_clocks(v) for v in x]
    return x


if __name__=='__main__':
    assert sys.argv[1:] in ([],['--emit'])
    result,table=run()
    path=ROOT_OUT/'summary.json'
    if sys.argv[1:]:
        with path.open('xb') as stream:stream.write((json.dumps(result,sort_keys=True,indent=1,allow_nan=False)+'\n').encode())
        with (ROOT_OUT/'candidates.csv').open('xb') as stream:stream.write(table)
    else:
        assert digest(no_clocks(result))==digest(no_clocks(read(path)))
        assert table==(ROOT_OUT/'candidates.csv').read_bytes()
    for key,p in result['pages'].items():
        print(key,p['common_indices'],[p['methods'][k]['full']['ranked'] for k in METHOD],p['original']['original_rate_equal'])
