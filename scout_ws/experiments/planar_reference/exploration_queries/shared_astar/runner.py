"""Restricted historical menu driver, with isolated pre- and post-processing."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from compare import *
from kernel import Continuation
from time import perf_counter_ns
from itertools import permutations
import resource
import gc

SOURCE=Path(__file__).resolve().parent
BASE=OUT/'shared_astar_01'
REG='8e4bc07ccdc4ab5523566d35f3e118c17c76215fa52437a37925e388c608a449'
COLD=OUT/'cold_01'
SHARED='shared_astar'
ORDER=('roadmap','full_grid',SHARED)
REF='341902571c84a56ba0acfaf00b2b0be00e9dbd8d63f3b548ccbed36a1b43bdca'


def pins():
    safe()
    pin(BASE/'REGISTERED.md',REG)
    pin(OUT/'RESULTS.sha256','33b41fb2d1fb5f58b00924d3937129ea2fe6bd712a832aeacf05864c5b1871c3')
    src=pin(HERE/'RESEARCH.sha256','2fe82820554038e9176b31075f2357162e03dfa56e4db41b2f24185a2744e384')
    for line in src.decode().splitlines():
        h,f=line.split('  ',1)
        pin(HERE/f,h)
    pin(COLD/'verified.json','9261355690fe5662af5c8f343c8635b07d50141c947aec703089c01f33d3033d')
    return {name:sha((SOURCE/name).read_bytes()) for name in ('kernel.py','runner.py','check.py','limits.py')}


def frozen():
    hashes=pins()
    assert hashes==read(BASE/'source_pins.json')['hashes']
    return hashes


def pages():
    sealed=read(COLD/'verified.json')
    for tag,c in CASES.items():
        case=sealed[tag]
        assert c['chain']==case['chain'] and c['targets']==[a['v'] for a in case['pages']]
        for a in case['pages']:
            path=COLD/tag/a['map']['name']
            pin(path,a['map']['sha256'])
            yield tag+'_v'+str(a['v']),path


def snapshot(g,folder,name,i):
    t=clocks()
    # A row contains x,y,h,gear,price,cursor. No priority queue dump is needed
    # to independently verify the lower bound of the entire unfinished cut.
    assert {u for u,x in g.best.items() if x.cursor<4}==g.active
    rows=np.array([(*u,node.g,node.cursor) for u,node in g.best.items()],dtype='<i8')
    assert rows.shape==(len(g.best),6)
    path=folder/(name+'_q'+str(i)+'.npz')
    with path.open('xb') as f:np.savez_compressed(f,labels=rows)
    return dict(file=path.name,sha256=sha(path.read_bytes()),bytes=path.stat().st_size,
                table_bytes=int(rows.nbytes),time=time_since(t))


def shared_query(g,l,port):
    l.checking(CAP)
    before=len(l.cache)
    t=start(l)
    plan=g.plan(port)
    cost=end(l,t)
    st=g.stats
    info=dict(goal=port,answer=pack(plan),charge=cost,search=st,not_admitted=l.not_admitted,
              memo_hit_keys=len(l.hits),memo_hit_positions=len({k[:2] for k in l.hits}),
              inherited_positions=len({k[:2] for k in l.inherited}),memo_keys_read=len(l.used),
              memo_positions_read=len({k[:2] for k in l.used}),memo_keys_inherited=len(l.inherited),
              new_cache=len(l.cache)-before,gate_refusals=dict(l.denials))
    assert len(l.used)==len(l.inherited)+info['new_cache']
    assert info['new_cache']+cost['forced']==cost['fresh']
    assert cost['requests']==cost['fresh']+cost['cache_hits']==2+st['checked']+cost['forced']
    assert l.requests<=CAP and l.not_admitted==int(l.requests==CAP and plan['status']=='work_budget')
    if plan['ok']:assert st['certified'] and cost['forced']==len(plan['word'])+1
    return info


def run_page(name,path,method,folder=None):
    base=clocks()
    m,initial,l,d,driven,proofs,bridge,setup=prepare(path,'full_grid' if method==SHARED else method)
    t0=time_since(base)
    t=clocks()
    if method==SHARED:
        del initial
        g=Continuation(l,m.root)
    else:g=initial
    init=time_since(t)
    rows=[]
    # Only the driver examines the nomination list. Neither the layer nor
    # Continuation has a reference to this dictionary or to the previous plans.
    for i,xyhg in enumerate(d['ordered']):
        port=tuple(xyhg)
        lower_ack=lower(m.root,port)+TICK
        if lower_ack>15_000_000_000:
            r=dict(goal=port,answer=dict(ok=False,status='lower_time_budget'))
        elif method==SHARED:
            r=shared_query(g,l,port)
            if folder:r['certificate']=snapshot(g,folder,name,i)
        else:
            r=query(method,g,l,port)
        r.update(index=i,lower_with_ack=lower_ack,queried='charge' in r)
        rows.append(r)
    spent=PAGE-g.remaining if method!='roadmap' else None
    life=None
    if method==SHARED:
        # Count retained labels including historical parent versions. This walk
        # is observational and not included in any timer for the search.
        live=set()
        for node in g.best.values():
            while node and node not in live:
                live.add(node)
                node=node.parent
        life=dict(current=len(g.best),active=len(g.active),reachable_objects=len(live),
                  historical_parents=len(live)-len(g.best),created=g.created,
                  container_and_label_shallow_bytes=sys.getsizeof(g.best)+sys.getsizeof(g.active)+sum(
                      sys.getsizeof(p)+sys.getsizeof(p.state)+sys.getsizeof(p.g) for p in live))
        del live,node
    t=clocks()
    if method==SHARED:g.close()
    else:
        del initial
    del g
    clear=time_since(t)
    assert PV.evidence_digest(m)==d['evidence']
    stamp=cache_hash(l)
    for row in rows:
        validate(m,driven,bridge,proofs,d['bootstrap'],method,row)
    score_t=score(m,rows,bridge,d['bootstrap'])
    assert PV.evidence_digest(m)==d['evidence'] and cache_hash(l)==stamp
    return dict(name=name,method=method,root=m.root,version=m.version,bootstrap=d['bootstrap'],
                evidence=d['evidence'],setup=setup,prepare_time=t0,init=init,release=clear,
                cache_after=stamp,layer_entries=len(l.cache),score_time=score_t,rows=rows,
                page_spent=spent,retained=life,process_highwater_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


def run(stage,label):
    hashs=frozen()
    if stage=='paired':
        first=read(BASE/'solo_01'/'verified.json')
        assert len(first['files'])==6 and first['hashes']==hashs
    folder=BASE/label
    folder.mkdir()
    certs=None
    if stage=='solo':
        certs=folder/'cuts'
        certs.mkdir()
    results={}
    orders=list(permutations(ORDER))
    for seq,(name,path) in enumerate(pages()):
        methods=(SHARED,) if stage=='solo' else orders[seq]
        output={}
        for which in methods:
            gc.collect()
            arm_data=run_page(name,path,which,certs)
            output[which]=arm_data
            print(stage,name,which,Counter(q['answer']['status'] for q in arm_data['rows']),
                  'pops',arm_data['page_spent'],flush=True)
        f=folder/(name+'.json')
        dump(f,dict(arms=output,order=methods,source_sha256=sha(path.read_bytes())))
        results[f.name]=sha(f.read_bytes())
    assert len(results)==6
    safe()
    dump(folder/'verified.json',dict(files=results,hashes=hashs,protocol=REG,
        study=stage,order=list(results),original_inputs=EXPECTED,baseline_seal=REF))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=['solo','paired','pin'])
    p.add_argument('label',nargs='?')
    a=p.parse_args()
    if a.mode=='pin':
        assert a.label is None
        dump(BASE/'source_pins.json',dict(hashes=pins(),protocol=REG))
    else:
        assert a.label and re.fullmatch(a.mode+'_[0-9]+',a.label)
        run(a.mode,a.label)
