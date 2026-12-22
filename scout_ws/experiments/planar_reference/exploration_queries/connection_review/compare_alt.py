"""Join only after the six-page independent run. No new planning."""
from diagnose import *
import alternative


def rank(rows):
    def key(q):
        s=q['service']
        a=q['answer']
        ns=s['ticks_with_ack']*TICK
        return -s['path_count']*1e9/ns,ns,-a['margin'],a['end'],False
    seq=sorted((q for q in rows if q.get('service',{}).get('single_eligible')),key=key)
    return dict(order=[r['index'] for r in seq],positions=len({tuple(q['goal'][:2]) for q in seq}),
        first=seq[0]['audit']['first'] if seq else None,word=seq[0]['answer']['word'] if seq else None,
        goal=seq[0]['goal'] if seq else None,rate=-key(seq[0])[0] if seq else None)


def stats(rows):
    return dict(nominations=len(rows),queries=sum(q['queried'] for q in rows),
        verified=sum(q['answer']['ok'] for q in rows),eligible=len(rank(rows)['order']),positions=rank(rows)['positions'],
        edges=sum(q['answer'].get('stats',{}).get('connected',0) for q in rows),
        graph_pops=sum(q['answer'].get('stats',{}).get('astar_pops',0) for q in rows),
        hybrids=sum(q['answer'].get('stats',{}).get('hybrid_calls',0) for q in rows),
        hybrid_pops=sum(q.get('local_hybrid_pops',0) for q in rows),
        **total(q['charge'] for q in rows if q['queried']))


def make_alt():
    folder=DEST/'alternative_01'
    seal=read(folder/'sealed.json')
    alg=json.loads(pin(folder/'algorithm.json',seal['sources']))
    assert alg['reg']==alternative.ALT and alg['script']==sha((HERE_D/'alternative.py').read_bytes())
    assert alg['driver']==sha((HERE_D/'trace.py').read_bytes())
    pin(DEST/'ALTERNATIVE.md',alternative.ALT)
    old=json.loads(pin(OUT/'four_01/verified.json','341902571c84a56ba0acfaf00b2b0be00e9dbd8d63f3b548ccbed36a1b43bdca'))
    ranks=read(OUT/'rate_review_01/summary.json')
    out=dict(registration=alg['reg'],original=sha((DEST/'trace_01/sealed.json').read_bytes()),
        sealed=sha((folder/'sealed.json').read_bytes()),script=sha(Path(__file__).read_bytes()),pages={},groups={})
    lines=[]
    for name,path,trace in catalog():
        f=name+'.json'
        alt=json.loads(pin(folder/f,seal['files'][f]))
        base=json.loads(pin(OUT/'four_01'/f,old['files'][f]))['arms']['roadmap']
        assert alt['evidence']==base['evidence']==trace['terrain'] and base['root']==alt['root']
        assert base['setup']['initial_cache']==alt['setup']['initial_cache']==trace['cache_before']
        assert alt['source']==trace['source_sha'] and len(base['rows'])==len(alt['rows'])
        prev,now=base['rows'],alt['rows']
        left,right=rank(prev),rank(now)
        assert left['order']==ranks['pages'][name]['methods']['roadmap']['full']['ranked']
        same=all(left[k]==right[k] for k in ('goal','first','word'))
        assert len(prev)==len(now)
        aux=[]
        for a,b in zip(prev,now):
            assert all(a[k]==b[k] for k in ('index','goal','queried','lower_with_ack'))
            for z in b['extra']:
                assert z['first']['tried']+z['second']['tried']<=16 and not z['first']['valid_tried']
                assert not z['first']['prior_proposed'] and not z['second']['prior_proposed']
                aux.append(dict(index=b['index'],start=z['start'],target=z['target'],original_trials=z['first']['tried'],
                    additional_trials=z['second']['tried'],ok=z['ok'],extra=z['charge']))
            def service_info(q):
                return {k:q.get('service',{}).get(k) for k in ('single_eligible','ticks_with_ack','path_count')}
            av,bv=service_info(a),service_info(b)
            i=a['index']
            lines.append(dict(page=name,index=i,goal=json.dumps(a['goal']),original_status=a['answer']['status'],
                alternative_status=b['answer']['status'],same_answer=a['answer']==b['answer'],
                same_word=a['answer'].get('word')==b['answer'].get('word') if a['answer']['ok'] and b['answer']['ok'] else None,
                original_rank=left['order'].index(i)+1 if i in left['order'] else None,
                alternative_rank=right['order'].index(i)+1 if i in right['order'] else None,
                same_winner_word_and_control=same,extra_calls=len(b['extra']),
                **{str(k)+'_'+field:row.get('charge',{}).get(k) for field,row in [('old',a),('new',b)] for k in KEYS+CLOCK},
                **{str(k)+'_'+field:v for field,p in [('old',av),('new',bv)] for k,v in p.items()},
                **{str(k)+'_delta':b.get('charge',{}).get(k,0)-a.get('charge',{}).get(k,0) for k in KEYS+CLOCK}))
        out['pages'][name]=dict(original=stats(prev),alternative=stats(now),old_rank=left,new_rank=right,
            same_winner_word_and_control=same,added=sorted(set(right['order'])-set(left['order'])),
            lost=sorted(set(left['order'])-set(right['order'])),supplements=aux)
    for group in ('indoor391','tunnel120','all'):
        g=[x for name,x in out['pages'].items() if name.startswith(group) or group=='all']
        out['groups'][group]={k:total(x[k] for x in g) for k in ('original','alternative')}
    assert len(lines)==44
    out['increased_request_rows']=[[q['page'],q['index'],q['requests_delta']] for q in lines if q['requests_delta']>0]
    out['decreased_request_rows']=[[q['page'],q['index'],q['requests_delta']] for q in lines if q['requests_delta']<0]
    out['winner_changes']=[k for k,p in out['pages'].items() if not p['same_winner_word_and_control']]
    out['changed_common_words']=[[q['page'],q['index']] for q in lines if q['same_word'] is False]
    stream=io.StringIO()
    w=csv.DictWriter(stream,fieldnames=list(lines[0]),lineterminator='\n')
    w.writeheader();w.writerows(lines)
    print(out['groups'],out['winner_changes'],out['changed_common_words'])
    return {'alternative.csv':stream.getvalue().encode(),'brief.json':(json.dumps(out,sort_keys=True,indent=1)+'\n').encode()}


if __name__=='__main__':
    assert sys.argv[1:] in ([],['--emit'])
    for file,body in make_alt().items():
        if sys.argv[1:]:
            with (DEST/file).open('xb') as s:s.write(body)
        else:assert body==(DEST/file).read_bytes()
