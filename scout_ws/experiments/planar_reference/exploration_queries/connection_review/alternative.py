"""One change to upper-level quick. Continue within the remaining trial slots on failed collinear arcs."""
from trace import *
from types import FunctionType

ALT='1a8bba5b50565d87ddf2a2be7c818567ced6a262db50e10ddf3c7b7de9ae8cbe'


def elbows_only(s,t,elbows):
    assert elbows is True
    return {w:k for w,k in connect.cluster(s,t,True).items() if k==2}


# Frozen function body with a restricted candidate generator. No module-global
# change inside connect, so Hybrid shots keep their original straight-only rule.
extra_quick=FunctionType(original_quick.__code__,dict(original_quick.__globals__,cluster=elbows_only),
                         original_quick.__name__,original_quick.__defaults__)
extra_quick.__kwdefaults__=original_quick.__kwdefaults__


def fill(layer,s,t,prior=None,*,elbows=True,limit=None):
    assert prior is None and limit==16
    answer,stats=original_quick(layer,s,t,prior,elbows=elbows,limit=limit)
    if answer or elbows or stats['tried']>=limit:return answer,stats
    assert stats['generated']==stats['tried']
    w=start(layer)
    alt,second=extra_quick(layer,s,t,elbows=True,limit=limit-stats['tried'])
    cost=end(layer,w)
    assert stats['tried']+second['tried']<=limit
    extras.append(dict(start=s,target=t,first=stats,second=second,ok=bool(alt),charge=cost))
    merged=dict(generated=stats['generated']+second['generated'],tried=stats['tried']+second['tried'],
                atom_checks=stats['atom_checks']+second['atom_checks'],
                first_denials=(stats['first_denials']+second['first_denials'])[:4],
                rejected=dict(Counter(stats['rejected'])+Counter(second['rejected'])),
                valid_tried=second['valid_tried'],prior_proposed=False)
    if alt:merged.update({k:second[k] for k in ('word','cost_ns','margin','legs')})
    return alt,merged


def run(name,f):
    global extras
    m,g,l,d,driven,proofs,bridge,setup=prepare(f,'roadmap')
    rows=[]
    for i,p in enumerate(d['ordered']):
        port=tuple(p)
        bound=lower(m.root,port)+TICK
        extras=[]
        if bound>15_000_000_000:
            q=dict(goal=port,answer=dict(ok=False,status='lower_time_budget'))
        else:q=query('roadmap',g,l,port)
        q.update(index=i,extra=extras,queried='charge' in q,lower_with_ack=bound)
        rows.append(q)
    stamp=cache_hash(l)
    for row in rows:
        validate(m,driven,bridge,proofs,d['bootstrap'],'roadmap',row)
    evaluation=score(m,rows,bridge,d['bootstrap'])
    assert PV.evidence_digest(m)==d['evidence'] and cache_hash(l)==stamp
    return dict(name=name,source=sha(f.read_bytes()),evidence=d['evidence'],root=m.root,setup=setup,
                bootstrap=d['bootstrap'],rows=rows,score_time=evaluation,cache_after=stamp,entries=len(l.cache))


if __name__=='__main__':
    assert not sys.argv[1:]
    safe()
    pin(DEST/'ALTERNATIVE.md',ALT)
    folder=DEST/'alternative_01'
    folder.mkdir()
    dump(folder/'algorithm.json',dict(reg=ALT,script=sha(Path(__file__).read_bytes()),driver=sha((HERE_D/'trace.py').read_bytes())))
    assert RM.quick is original_quick and connect.quick is original_quick
    RM.quick=fill
    records={}
    for name,f in pages():
        result=run(name,f)
        path=folder/(name+'.json')
        dump(path,result)
        records[path.name]=sha(path.read_bytes())
        print(name,Counter(q['answer']['status'] for q in result['rows']),
              'fill',[(q['index'],x['first']['tried'],x['second']['tried'],x['ok']) for q in result['rows'] for x in q['extra']],flush=True)
    safe()
    assert connect.quick is original_quick and len(records)==6
    dump(folder/'sealed.json',dict(files=records,sources=sha((folder/'algorithm.json').read_bytes())))
