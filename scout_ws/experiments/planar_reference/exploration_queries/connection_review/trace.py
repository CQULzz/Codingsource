"""Read-only observer for the original lazy roadmap on the registered six numeric pages."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from compare import *
import scout_navigation.roadmap as RM

HERE_D=Path(__file__).resolve().parent
DEST=OUT/'connection_review_01'
COLD=OUT/'cold_01'
REG_D='08b70a9060ae653840dee52fc32844b6f3f8f34864b4a58a7692d132cecb2d6b'
KEYS=('requests','fresh','cache_hits','forced')
CLOCK=('cpu_ns','thread_ns','wall_ns')
original_quick=RM.quick
original_hybrid=RM.hybrid


def source():
    safe()
    pin(DEST/'REGISTERED.md',REG_D)
    pin(HERE/'common.py','bd8393693644605916d746d8871877f8f6eed08ed4692d6977f6cfae33e80a42')
    pin(HERE/'compare.py','a4604c124694ad75e1f026881f2a8b6cfcfc131a0ab442eed6ba7b982f2e7d03')
    return json.loads(pin(COLD/'verified.json','9261355690fe5662af5c8f343c8635b07d50141c947aec703089c01f33d3033d'))


def pages():
    cases=source()
    for tag,c in CASES.items():
        x=cases[tag]
        assert x['chain']==c['chain'] and [p['v'] for p in x['pages']]==c['targets']
        for p in x['pages']:
            f=COLD/tag/p['map']['name']
            pin(f,p['map']['sha256'])
            yield tag+'_v'+str(p['v']),f


class EdgeBook(dict):
    """Observe dict.get at both optimistic expansion and ordered real-gear binding."""
    def __init__(self,g):
        super().__init__()
        self.g=g
        self.owners={}

    def __setitem__(self,k,v):
        assert k not in self
        super().__setitem__(k,v)
        self.owners[k]=self.g.idx

    def get(self,k,*args):
        value=super().get(k,*args)
        g=self.g
        if g.phase=='optimistic':
            g.lookups+=1
            if value is not None:
                g.encounters[(k,self.owners[k],bool(value['ok']))]+=1
        elif g.phase=='binding':
            g.path[-1]['bound'].append(dict(start=k[0],target=k[1],
                hit=None if value is None else value['ok'],owner=self.owners.get(k),
                arrival=value.get('end') if value else None,price=value.get('ns') if value else None))
        return value


def quick(layer,s,t,prior=None,*,elbows=True,limit=None):
    assert prior is None and limit==16
    w=start(layer)
    decision,log=original_quick(layer,s,t,prior=prior,elbows=elbows,limit=limit)
    current.update(quick=dict(**log,elbows=elbows,limit=limit,charge=end(layer,w)),quick_ok=decision is not None)
    return decision,log


def hybrid(layer,s,t,*,cap,upper=None):
    assert cap==120 and upper is None
    w=start(layer)
    a,r=original_hybrid(layer,s,t,cap=cap,upper=upper)
    current.update(hybrid=dict(**r,charge=end(layer,w)))
    return a,r


class Trace(Roadmap):
    def _astar(self,s,t,cap):
        self.phase='optimistic'
        self.encounters=Counter()
        self.lookups=0
        w=start(self.layer)
        path,pops,status=super()._astar(s,t,cap)
        timing=end(self.layer,w)
        assert not timing['requests']
        self.path.append(dict(round=len(self.path)+1,cap=cap,pops=pops,status=status,optimistic=path,
            lookups=self.lookups,charge=timing,hits=[dict(start=k[0],target=k[1],owner=idx,ok=ok,occurrences=c)
                for (k,idx,ok),c in self.encounters.items()],bound=[]))
        self.phase='binding'
        return path,pops,status

    def _connect(self,s,t,hybrid_cap):
        global current
        current=self.path[-1]['bound'][-1]
        assert current['start']==s and current['target']==t and current['hit'] is None
        current.update(hybrid_cap=hybrid_cap,ordinal=self.n_connected+1)
        w=start(self.layer)
        result=super()._connect(s,t,hybrid_cap)
        cost=end(self.layer,w)
        if result is not None:self.n_connected+=1
        current.update(charge=cost,stored=result is not None,ok=bool(result and result['ok']),
                       arrival=result.get('end') if result else None,price=result.get('ns') if result else None,
                       word=result.get('word') if result else None)
        if result is None:assert hybrid_cap==0 and not current['quick_ok']
        return result


def trace_page(name,f):
    m,g,l,d,driven,proofs,bridge,setup=prepare(f,'roadmap')
    assert not g.edges and not g.previous and not g.solution
    g.__class__=Trace
    g.edges=EdgeBook(g)
    g.phase='idle'
    rows=[]
    for idx,p in enumerate(d['ordered']):
        t=tuple(p)
        if lower(m.root,t)+TICK>15_000_000_000:
            rows.append(dict(index=idx,goal=t,answer=dict(ok=False,status='lower_time_budget')))
            continue
        g.idx=idx;g.n_connected=0;g.path=[]
        row=query('roadmap',g,l,t)
        g.phase='idle'
        row.update(index=idx,rounds=g.path)
        stat=row['answer']['stats']
        assert len(g.path)==stat['searches'] and sum(r['pops'] for r in g.path)==stat['astar_pops']
        assert g.n_connected==stat['connected']
        new=[b for k in g.path for b in k['bound'] if 'charge' in b]
        assert sum('hybrid' in b for b in new)==stat['hybrid_calls']
        assert row['charge']['requests']==2+sum(z['charge']['requests'] for z in new)+row['charge']['forced']
        row['fixed_requests']=dict(endpoints=2,final_replay=row['charge']['forced'])
        if row['answer']['status']=='hybrid_budget':
            b=g.path[-1]['bound'][-1]
            assert b['hybrid_cap']==0 and not b['stored'] and not b['quick_ok']
        if row['answer']['status']=='edge_budget':
            b=g.path[-1]['bound'][-1]
            assert b['hit'] is None and 'charge' not in b and stat['connected']==12
        rows.append(row)
    return dict(name=name,root=m.root,terrain=d['evidence'],cache_before=setup['initial_cache'],
                cache_after=cache_hash(l),source_sha=sha(f.read_bytes()),rows=rows)


def main():
    safe()
    assert original_quick is connect.quick and original_hybrid is connect.hybrid
    RM.quick=quick;RM.hybrid=hybrid
    folder=DEST/'trace_01'
    folder.mkdir()
    pins={}
    for name,f in pages():
        data=trace_page(name,f)
        path=folder/(name+'.json')
        dump(path,data)
        pins[path.name]=sha(path.read_bytes())
        print(name,Counter(q['answer']['status'] for q in data['rows']),flush=True)
    safe()
    dump(folder/'sealed.json',dict(protocol=REG_D,files=pins,script=sha(Path(__file__).read_bytes())))


if __name__=='__main__':main()
