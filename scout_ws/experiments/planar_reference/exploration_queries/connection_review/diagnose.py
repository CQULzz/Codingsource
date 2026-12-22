"""Join diagnostic ledgers only after the original prefix trace and local probe are sealed."""
from probe import *


def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items() if k not in CLOCK+('rounds','fixed_requests')}
    if isinstance(x,list):return list(map(clean,x))
    return x


def make():
    p=read(DEST/'primitive_probe.json')
    assert p['script']==sha((HERE_D/'probe.py').read_bytes())
    assert p['original']==sha((DEST/'trace_01/sealed.json').read_bytes())
    seal=json.loads(pin(OUT/'four_01/verified.json','341902571c84a56ba0acfaf00b2b0be00e9dbd8d63f3b548ccbed36a1b43bdca'))
    previous=read(OUT/'rate_review_01/summary.json')
    assert sha((OUT/'rate_review_01/summary.json').read_bytes())==read(OUT/'rate_review_01/brief.json')['summary_sha']
    evidence=dict(protocol=REG_D,probes=sha((DEST/'primitive_probe.json').read_bytes()),trace=p['original'],
                  script=sha(Path(__file__).read_bytes()),pages={})
    detailed=[];all_rows=[]
    for name,f,x in catalog():
        raw=json.loads(pin(OUT/'four_01'/(name+'.json'),seal['files'][name+'.json']))['arms']['roadmap']
        assert raw['cache_after']==x['cache_after'] and raw['setup']['initial_cache']==x['cache_before']
        assert raw['root']==x['root'] and raw['evidence']==x['terrain']
        evidence['pages'][name]=page=dict(root=x['root'],full_match=True,failures=[],probe_indices=[])
        bylink={tuple(k):probe for probe in p['pages'][name] for k in probe['links']}
        assert len(x['rows'])==len(raw['rows'])
        outcomes=previous['pages'][name]['methods']
        counter=Counter()
        for q,y in zip(x['rows'],raw['rows']):
            idx=q['index']
            assert q['goal']==y['goal'] and idx==y['index'] and q['answer']==y['answer']
            if y['queried']:
                assert clean(q)==clean({k:v for k,v in y.items() if k not in ('audit','service','queried','lower_with_ack')})
            rec=dict(page=name,index=idx,goal=json.dumps(q['goal']),status=q['answer']['status'],issued=y['queried'],
                original_rank=(outcomes['roadmap']['full']['ranked'].index(idx)+1 if idx in outcomes['roadmap']['full']['ranked'] else None),
                original_candidate_won=outcomes['roadmap']['full']['ranked'][:1]==[idx],
                grid_winner=outcomes['full_grid']['full']['ranked'][:1]==[idx],
                continued_winner=outcomes['shared_astar']['full']['ranked'][:1]==[idx],
                **{k:q.get('charge',{}).get(k) for k in KEYS},original_cpu_ns=y.get('charge',{}).get('cpu_ns'))
            if not q['answer']['ok']:page['failures'].append([idx,q['answer']['status']])
            ev=Counter(ports=1,issued=int(y['queried']),verified=int(y['answer']['ok']))
            ev.update({k:q['charge'][k] for k in KEYS} if y['queried'] else {})
            for r in q.get('rounds',[]):
                ev.update(rounds=1,graph_pops=r['pops'],optimistic_lookups=r['lookups'],
                    optimistic_rejected_hits=sum(e['occurrences'] for e in r['hits'] if not e['ok']))
                for j,b in enumerate(r['bound'],1):
                    ev.update(attempted_bindings=1)
                    quick=b.get('quick',{});hy=b.get('hybrid',{})
                    if b['hit'] is not None:
                        status='cached_accepted' if b['hit'] else 'cached_rejected'
                        ev.update({status:1})
                    elif 'charge' not in b:
                        status='before_edge_budget';ev.update(edge_limit=1)
                    else:
                        status='primitive' if b['quick_ok'] else 'hybrid_'+hy['status'] if hy else 'second_hybrid_unavailable'
                        ev.update(quick_calls=1,quick_accepted=int(b['quick_ok']),quick_tried=quick['tried'],
                            quick_requests=quick['charge']['requests'],connected=int(b['stored']),
                            hybrid_started=int(bool(hy)),hybrid_pops=hy.get('pops',0),
                            hybrid_requests=hy.get('charge',{}).get('requests',0),
                            second_call_unavailable=int(status=='second_hybrid_unavailable'))
                    probe=bylink.get((idx,r['round'],j),{})
                    if probe:page['probe_indices'].append(probe['index'])
                    proof=probe.get('first_approved') or {}
                    detailed.append(dict(page=name,index=idx,round=r['round'],hop=j,graph_pops_this_round=r['pops'],
                        start=json.dumps(b['start']),target=json.dumps(b['target']),arrival=json.dumps(b['arrival']),
                        status=status,owner=b['owner'],edge_price_ns=b.get('price'),original_quick_n=quick.get('tried'),
                        quick_elbows=quick.get('elbows'),quick_why=json.dumps(quick.get('rejected',{})),
                        first_denial=json.dumps(quick.get('first_denials',[])[:1]),quick_requests=quick.get('charge',{}).get('requests'),
                        hybrid_cap=b.get('hybrid_cap'),hybrid_status=hy.get('status'),hybrid_pops=hy.get('pops'),
                        hybrid_requests=hy.get('charge',{}).get('requests'),**{k:b.get('charge',{}).get(k) for k in KEYS},
                        probe=probe.get('index'),extra_tried=len(probe['trials']) if probe else None,
                        extra_proved_price_ns=proof.get('price_ns'),original_baseline_unchanged=True))
            assert ev['connected']==q['answer'].get('stats',{}).get('connected',0)
            all_rows.append(dict(rec,**{k:ev[k] for k in ('rounds','graph_pops','optimistic_rejected_hits','attempted_bindings',
                'cached_accepted','cached_rejected','connected','quick_calls','quick_accepted','quick_tried',
                'quick_requests','hybrid_started','hybrid_pops','hybrid_requests','second_call_unavailable','edge_limit')}))
            counter.update(ev)
        page['totals']=dict(counter)
    evidence['total']=dict(sum((Counter(r['totals']) for r in evidence['pages'].values()),Counter()))
    alltests=sum(p['pages'].values(),[])
    evidence['diagnostic_only']=dict(distinct=len(alltests),linked=sum(len(t['links']) for t in alltests),
          succeeded=sum(bool(t['first_approved']) for t in alltests),tried=sum(len(t['trials']) for t in alltests),
          trials=total(t['probe_charge'] for t in alltests),
          independent_audit=total(t['first_approved']['audit_charge'] for t in alltests if t['first_approved']),
          original_scan_repeat=total(t['known_failures_recheck'] for t in alltests if t['known_failures_recheck']))
    out={'summary.json':(json.dumps(evidence,sort_keys=True,indent=1)+'\n').encode()}
    for fn,rows in [('queries.csv',all_rows),('steps.csv',detailed)]:
        stream=io.StringIO()
        w=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader();w.writerows(rows)
        out[fn]=stream.getvalue().encode()
    print(evidence['total'],evidence['diagnostic_only'])
    return out

if __name__=='__main__':
    assert sys.argv[1:] in ([],['--emit'])
    for f,data in make().items():
        if sys.argv[1:]:
            with (DEST/f).open('xb') as out:out.write(data)
        else:assert data==(DEST/f).read_bytes()
