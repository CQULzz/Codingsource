"""Cross-check frozen-word control prefixes against only the actually linked original controls."""
from rank import *
from collections import Counter

def runcheck():
    locks()
    s=read(ROOT_OUT/'summary.json')
    assert s['code']==sha((CODE).read_bytes())
    assert s['protocol']==SCOPE and s['new_searches']==s['new_layer_requests']==0
    candidates=list(csv.DictReader((ROOT_OUT/'candidates.csv').open()))
    assert len(candidates)==220 and sum(q['queried']=='True' for q in candidates)==200
    history=read(OUT/'cold_01/verified.json')
    cases={}
    total_common=total_pair=changes=0
    summary={}
    for tag,case in history.items():
        path=OUT/'cold_01'/tag/'frames.jsonl'
        frames=[json.loads(b) for b in pin(path,case['ledger']).splitlines()]
        cases[tag]=dict(chain=case['chain'],last_confirmed=case['approved_controls_checked'])
        assert frames[-1]['v']==case['versions']
        for page in case['pages']:
            v=page['v']
            name=tag+'_v'+str(v)
            p=s['pages'][name]
            eligible_sets=[]
            for method in METHOD:
                items=[q for q in candidates if q['page']==name and q['method']==method]
                ok=[q for q in items if q['status']=='eligible']
                def tie(q):
                    return (-int(q['path_gain'])*1.e9/(int(q['ticks_with_ack'])*TICK),int(q['ticks_with_ack']),
                            -float(q['margin']),tuple(json.loads(q['end'])),False)
                order=[int(q['port_index']) for q in sorted(ok,key=tie)]
                assert order==p['methods'][method]['full']['ranked']
                eligible_sets.append(set(order))
                if p['common_indices']:
                    common=p['methods'][method]['common']
                    assert common['ranked']==[i for i in order if i in p['common_indices']]
                    assert common['winner']==p['methods'][R]['common']['winner']
                else:assert p['methods'][method]['common'] is None
            assert sorted(set.intersection(*eligible_sets))==p['common_indices']
            total_common+=bool(p['common_indices'])
            for u in p['pairs'].values():
                if u['joint']:
                    total_pair+=1
                    changes+=u['within_left']!=u['within_right']
            original=p['methods'][R]['full']['winner']
            assert p['original']['original_rate_equal']
            until=min([y['v'] for y in case['pages'] if y['v']>v] or [case['versions']])
            actual=[r['control_preview'] for r in frames[v-1:until-1]]
            if original:
                assert len(actual)==0 or len(actual)==original['ticks']
                trace=control_trace(p['root'],original['word'])
                assert all(close(a,t[:2]) for a,t in zip(actual,trace))
            else:assert not actual
            linked={}
            for method in METHOD:
                w=p['methods'][method]['full']['winner']
                if not w or not actual:
                    linked[method]=None
                    continue
                ts=control_trace(p['root'],w['word'])
                mismatch=next((i for i,(a,b) in enumerate(zip(actual,ts),1) if not close(a,b[:2])),None)
                if method!=R:
                    recorded=p['pairs'][R+'__'+method]['full']['first_different_predicted_control']
                    assert mismatch==(recorded['tick_1based'] if recorded else None)
                linked[method]=dict(same_prefix=(mismatch-1 if mismatch else min(len(actual),len(ts))),
                    first_different_tick=mismatch,original_issued_version=v+mismatch-1 if mismatch else None,
                    original_command=actual[mismatch-1] if mismatch else None,
                    alternative_prediction=ts[mismatch-1][:2] if mismatch else None)
            summary[name]=dict(ordered=p['ordered'],common=p['common_indices'],confirmed_original_count=len(actual),
                confirmed_vs_frozen_prediction=linked,original_issued=p['original']['issued'],
                winners={k:p['methods'][k]['full']['winner'] for k in METHOD},
                common_winner=p['methods'][R]['common']['winner'] if p['common_indices'] else None,
                status={k:dict(Counter(r['status'] for r in candidates if r['page']==name and r['method']==k)) for k in METHOD})
    assert total_common==3 and total_pair==42 and changes==0
    return dict(scope='No new query. Only original control prefixes linked in the cold ledger, alternatives are predictions.',
            summary_sha=sha((ROOT_OUT/'summary.json').read_bytes()),table_sha=sha((ROOT_OUT/'candidates.csv').read_bytes()),
            cases=cases,pages=summary,nonempty_five_way=total_common,nonempty_pairwise=total_pair,
            pairwise_intersection_winner_changes=changes,first_difference=s['first_difference'],
            original_only=s['original_only'],cost=s['cases'])

if __name__=='__main__':
    assert sys.argv[1:] in ([],['--emit'])
    data=runcheck()
    f=ROOT_OUT/'brief.json'
    if sys.argv[1:]:
        with f.open('xb') as stream:stream.write((json.dumps(data,sort_keys=True,indent=1)+'\n').encode())
    else:assert digest(data)==digest(read(f))
    print('linked original controls',sum(p['confirmed_original_count'] for p in data['pages'].values()),sha(f.read_bytes()))
