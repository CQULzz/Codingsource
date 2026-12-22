"""Read-only recomputation of paired charges, service and differences. No planner or map imports."""
import csv
from collections import Counter
import io
import json
import os
import sys
import argparse
from pathlib import Path
from hashlib import sha256
from itertools import permutations

assert __debug__ and os.nice(0)>=15
HERE=Path(__file__).resolve().parent
OUT=HERE.parents[3]/'evidence/garage/planar_reference_01/exploration_queries_01'
B=OUT/'shared_astar_01'
ORDER=('roadmap','full_grid','shared_astar')
R,G,A=ORDER
CLOCK=('cpu_ns','thread_ns','wall_ns')
KEYS=CLOCK+('requests','fresh','cache_hits','forced')
SEARCH=('pops','resumes','completed','stale','improvements','closed_reopens','discarded_partial','reordered','refinements','new_exact_keys','checked')
METER=('not_admitted','memo_hit_positions','memo_hit_keys','memo_keys_inherited','inherited_positions','new_cache')


def sha(x):
    return sha256(x.read_bytes()).hexdigest()


def read(x,h=None):
    if h:assert sha(x)==h,x
    return json.loads(x.read_bytes())


def add(items,keys=KEYS):
    out=dict.fromkeys(keys,0)
    for item in items:
        for k in keys:
            out[k]+=item.get(k,0)
    if keys==KEYS:
        assert out['requests']==out['cache_hits']+out['fresh'] and out['fresh']>=out['forced']
    return out


def disposition(q):
    a=q['answer']
    if not a['ok']:return a['status']
    if not q['audit']['bootstrap_ok']:return 'bootstrap_proof_mismatch'
    s=q['service']
    if not s['nominal_pass']:return 'nominal_time_budget'
    if not s['ticks_pass']:return 'control_ticks_budget'
    if not s['single_eligible']:return 'no_positive_gain'
    return 'single_eligible'


def keep(q,eligible):
    return q.get('service',{}).get('single_eligible',False) if eligible else q['answer']['ok']


def compare(a,b,eligible):
    assert [q['goal'] for q in a]==[q['goal'] for q in b]
    l={q['index'] for q in a if keep(q,eligible)}
    r={q['index'] for q in b if keep(q,eligible)}
    both=sorted(l&r)
    return dict(left=sorted(l-r),right=sorted(r-l),both=both,
        different_gear=[i for i in both if a[i]['answer']['end'][3]!=b[i]['answer']['end'][3]],
        different_word=[i for i in both if a[i]['answer']['word']!=b[i]['answer']['word']],
        price_ns=[a[i]['answer']['ns']-b[i]['answer']['ns'] for i in both],
        ticks=[a[i]['service']['ticks_with_ack']-b[i]['service']['ticks_with_ack'] for i in both],
        gain=[a[i]['service']['path_count']-b[i]['service']['path_count'] for i in both],
        left_Q=add(a[i]['charge'] for i in both),right_Q=add(b[i]['charge'] for i in both))


def clean(obj):
    if isinstance(obj,dict):
        return {k:clean(v) for k,v in obj.items() if k not in CLOCK+('cpu_ms','wall_ms','certificate')}
    if isinstance(obj,list):return [clean(x) for x in obj]
    return obj


def cost(a,mp,paired):
    xs=a['rows']
    q=[x for x in xs if x['queried']]
    charges=add(x['charge'] for x in q)
    times=lambda k:add((a[k] for _ in (1,)),CLOCK) if paired or a['method']==A else None
    overhead=add([a['init'],a['release']],CLOCK) if 'init' in a else {}
    qfull=add([charges,overhead])
    success=[x for x in q if x['answer']['ok']]
    eligible=[x for x in success if x['service']['single_eligible']]
    sums=dict(Q=charges,first=q[0]['charge'],later=add(x['charge'] for x in q[1:]),
              Q_failed=add(x['charge'] for x in q if not x['answer']['ok']),Q_verified=add(x['charge'] for x in success),
              init=times('init'),release=times('release'),Q_with_setup=qfull,MPQ=add([mp,qfull]),
              model_setup=times('prepare_time'),validation=add(x['audit']['validation_charge'] for x in success),score=a['score_time'])
    def nums(X):
        return [len(X),len({tuple(x['goal'][:2]) for x in X})]
    data=dict(nominated=nums(xs),queried=nums(q),verified=nums(success),eligible=nums(eligible),
        policy=nums([x for x in success if x['service']['policy_first']]),
        within_ticks=nums([x for x in success if x['service']['ticks_pass']]),
        exclusion=dict(Counter(map(disposition,xs))),costs=sums,meter=add(q,METER),direct_pops=a['page_spent'])
    if a['method']==A:
        st=[x['search'] for x in q]
        assert sum(i['pops'] for i in st)==a['page_spent']<=200000
        data.update(search=add(st,SEARCH),rekey=add((z['rekey'] for z in st),CLOCK),
            previous_targets=[x['index'] for x in q if x['search']['preexisting_target']],
            previous_closed_targets=[x['index'] for x in q if x['search']['preexisting_target'] and x['search']['preexisting_target']['cursor']==4],
            cap_hits=[x['index'] for x in q if x['not_admitted']],
            memory=dict(end=a['retained'],max_heap_slots=max(z['heap_peak'] for z in st),
                        process_highwater_kib=a['process_highwater_kib']))
    return data


def delta(nums):
    return dict(n=len(nums),lower=sum(x<0 for x in nums),equal=nums.count(0),higher=sum(x>0 for x in nums),
                sum=sum(nums),mean=sum(nums)/len(nums) if nums else None)


def group(ps):
    data=dict(first={},paired={},pairs={},MP=add(p['MP'] for p in ps),M=add(p['M'] for p in ps),P=add(p['P'] for p in ps))
    for run in ('first','paired'):
        for name in ORDER:
            ars=[p[run][name] for p in ps]
            attrs={k:[sum(a[k][i] for a in ars) for i in (0,1)] for k in ('nominated','queried','verified','policy','within_ticks','eligible')}
            attr=attrs['queried'][0]
            costs={k:add(a['costs'][k] for a in ars) for k in ('first','later','Q','Q_verified','Q_failed','Q_with_setup','MPQ','validation')}
            costs['score']=add((a['costs']['score'] for a in ars),CLOCK)
            data[run][name]=dict(**attrs,exclusion=dict(sum((Counter(a['exclusion']) for a in ars),Counter())),
                costs=costs,meter=add((a['meter'] for a in ars),METER),
                direct_pops=sum(a['direct_pops'] for a in ars) if name!=R else None,
                average_cpu_ns={k:{'query':costs[k]['cpu_ns']/attr,
                                   'query_xy':costs[k]['cpu_ns']/attrs['queried'][1],
                                   'nomination':costs[k]['cpu_ns']/attrs['nominated'][0]} for k in ('Q','Q_with_setup','MPQ')})
            if name==A:
                data[run][name].update(search=add((a['search'] for a in ars),SEARCH),
                    rekey=add((a['rekey'] for a in ars),CLOCK),
                    received_old_goals=sum(len(a['previous_targets']) for a in ars),
                    already_closed=sum(len(a['previous_closed_targets']) for a in ars))
    for pair in ps[0]['pairs']:
        data['pairs'][pair]={}
        for level in ('verified','eligible'):
            seq=[p['pairs'][pair][level] for p in ps]
            data['pairs'][pair][level]=dict(**{k:sum(len(r[k]) for r in seq) for k in ('both','left','right','different_word','different_gear')},
                **{k:delta([x for r in seq for x in r[k]]) for k in ('price_ns','ticks','gain')},
                **{k:add(r[k] for r in seq) for k in ('left_Q','right_Q')})
    return data


def assemble():
    pins=read(B/'source_pins.json')
    assert sha(B/'REGISTERED.md')==pins['protocol']
    for f,h in pins['hashes'].items():assert sha(HERE/f)==h
    assert read(B/'boundary.json')['hashes']==pins['hashes']
    sol=read(B/'solo_01/verified.json')
    pair=read(B/'paired_01/verified.json')
    cert=read(B/'solo_01_audit.json')
    assert sol['hashes']==pair['hashes']==cert['hashes']==pins['hashes']
    assert cert['source']==sha(B/'solo_01/verified.json')
    first=read(OUT/'four_01/verified.json',sol['baseline_seal'])
    source=read(OUT/'summary.json','6e470eb87c3f6d5cc0f446329b027266321bb7e3d044a8646d9f314cd5771d9e')
    assert sol['order']==pair['order'] and set(sol['order'])==set(first['files'])
    data=dict(source_pins=pins,solo_sha256=cert['source'],paired_sha256=sha(B/'paired_01/verified.json'),
              audit_sha256=sha(B/'solo_01_audit.json'),first_four_sha256=sol['baseline_seal'],pages={},groups={},
              units='ns except where named, counts [poses, per-page unique XY], MPQ includes new method init and release where separately measured',
              scope='fixed historical menu only, no alternative command sent')
    rows=[]
    for k,f in enumerate(sol['order']):
        case=f[:-5]
        reference=source['pages'][case]
        rec=read(OUT/'four_01'/f,first['files'][f])['arms']
        old={m:rec[m] for m in (R,G)}
        solo=read(B/'solo_01'/f,sol['files'][f])
        timing=read(B/'paired_01'/f,pair['files'][f])
        assert timing['source_sha256']==solo['source_sha256']
        old[A]=solo['arms'][A]
        now=timing['arms']
        assert tuple(timing['order'])==list(permutations(ORDER))[k]
        audited=cert['evidence'][case]
        proofs={q['index']:q for q in audited['rows']}
        r=reference['common']
        output=dict(case=reference['case'],order=timing['order'],M=r['M'],P=r['P'],MP=r['MP'],refresh=r['refresh'],
              observed_root=reference['root'],evidence=reference['evidence'],menu_sha=reference['menu_sha256'],
              original_choice=reference['original_choice_index'],checked_arcs=sum(q['checked_outgoing'] for q in proofs.values()),
              audit_clock=audited['check_time'],first={},paired={},pairs={})
        for m in ORDER:
            assert now[m]['setup']['initial_cache']==old[m]['setup']['initial_cache']==reference['initial_cache_sha256']
            assert now[m]['root']==old[m]['root']==reference['root']
            assert now[m]['evidence']==old[m]['evidence']==reference['evidence']
            assert now[m]['cache_after']==old[m]['cache_after']
            assert clean(old[m]['rows'])==clean(now[m]['rows']),(case,m)
            assert old[m]['layer_entries']==now[m]['layer_entries']
            output['first'][m]=cost(old[m],r['MP'],False)
            output['paired'][m]=cost(now[m],r['MP'],True)
        for u,v in [(R,A),(G,A),(R,G)]:
            z={key:compare(now[u]['rows'],now[v]['rows'],key=='eligible') for key in ('verified','eligible')}
            if (u,v)==(G,A):assert all(x==0 for x in z['verified']['price_ns'])
            if u==R:assert all(x>=0 for x in z['verified']['price_ns'])
            output['pairs'][u+'__'+v]=z
        data['pages'][case]=output
        for i,q in enumerate(old[A]['rows']):
            a=q['answer']
            st=q.get('search',{})
            proof=proofs.get(i,{})
            assert q['queried']==(i in proofs)==(q['lower_with_ack']<=15_000_000_000)
            if q['queried']:
                assert proof['independently_proved_and_replayed']==a['ok']
                assert sha(B/'solo_01/cuts'/q['certificate']['file'])==q['certificate']['sha256']
            tab=dict(page=case,index=i,goal=json.dumps(q['goal']),queried=q['queried'],nominal_lower_ack=q['lower_with_ack'],
                eligibility=disposition(q),status=a['status'],cut_proved=proof.get('independently_proved_and_replayed'),
                frontier_min_ns=proof.get('independent_frontier_min_ns'),incumbent_ns=proof.get('incumbent_ns'),
                prior_target_cursor=(st.get('preexisting_target') or {}).get('cursor'),
                pending_at_end=proof.get('pending'),partial_at_end=proof.get('partial'),
                stopped_phase=st.get('stopped_phase'),cursor=(st.get('paused') or {}).get('cursor'),
                **{t:st.get(t) for t in SEARCH},**{t:q.get(t) for t in METER},
                rekey_cpu_ns=st.get('rekey',{}).get('cpu_ns'),solo_cpu_ns=q.get('charge',{}).get('cpu_ns'),
                solo_wall_ns=q.get('charge',{}).get('wall_ns'))
            for m in ORDER:
                t=now[m]['rows'][i]
                assert t['goal']==q['goal'] and t['queried']==q['queried']
                s=t.get('service',{})
                for key,val in dict(classification=disposition(t),ns=t['answer'].get('ns'),
                    ticks=s.get('ticks_with_ack'),views=s.get('path_count'),end=str(t['answer'].get('end','')),
                    **{j:t.get('charge',{}).get(j) for j in KEYS}).items():
                    tab[m+'_'+key]=val
            rows.append(tab)
    assert len(rows)==44 and sum(x['queried'] for x in rows)==40
    for case in ('indoor391','tunnel120'):
        items=[p for p in data['pages'].values() if p['case']==case]
        g=group(items)
        h=source['prefixes'][case]['history']
        g['history']={k:h[k] for k in ('first','last','ingest','old_arcs','refresh','rechecked')}
        if case=='indoor391':
            g['fixed_history_accounting_cpu_ns']={m:h['ingest']['cpu_ns']+g['P']['cpu_ns']+g['paired'][m]['costs']['Q_with_setup']['cpu_ns'] for m in ORDER}
        data['groups'][case]=g
    text=io.StringIO()
    writer=csv.DictWriter(text,fieldnames=list(rows[0]),lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return data,text.getvalue().encode()


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--emit',action='store_true')
    args=p.parse_args()
    data,tsv=assemble()
    for filename,b in [('summary.json',(json.dumps(data,indent=1,sort_keys=True,allow_nan=False)+'\n').encode()),('queries.csv',tsv)]:
        if args.emit:
            with (B/filename).open('xb') as stream:stream.write(b)
        else:assert (B/filename).read_bytes()==b
        print(filename,sha(B/filename))
