"""Posterior proof checker. Re-read snapshot cuts, not heap priorities or search choices."""
from runner import *
from kernel import light
from summary import independently_walk
from scout_navigation.refine import turn_bound
from scout_navigation.lattice import next_state, ns


def inspect_cut(layer,folder,item,start,prev):
    ref=item['certificate']
    path=folder/'cuts'/ref['file']
    pin(path,ref['sha256'])
    with np.load(path,allow_pickle=False) as reader:
        a=reader['labels']
    assert a.shape[1]==6 and a.dtype.str=='<i8'
    labels={(x,y,h,k):(price,cursor) for x,y,h,k,price,cursor in a.tolist()}
    st=item['search']
    assert len(labels)==len(a)==st['labels_after'] and labels[start][0]==0
    assert prev.keys()<=labels.keys()
    reopen=improved=0
    for u,(price,cursor) in prev.items():
        newp,newc=labels[u]
        assert newp<=price
        if newp==price:assert newc>=cursor
        else:
            improved+=1
            if cursor==4:reopen+=1
    assert reopen<=st['closed_reopens'] and improved<=st['improvements']
    t=tuple(item['goal'])
    pending=seen=edges=valid=partial=0
    lower_exact=upper=None
    matching=[]
    for u,(cost,cursor) in labels.items():
        assert 0<=u[2]<16 and u[3] in (-1,0,1) and -1<=cursor<=4 and cost>=0
        if u!=start:assert cost>0
        if u[:3]==t[:3] and (t[3] is None or u[3]==t[3]):
            matching.append((cost,u))
        if cursor<4:
            pending+=1
            partial+=int(cursor>=0)
            lb=turn_bound(u,t)
            assert 0<=light(u,t)<=lb
            value=cost+lb
            if lower_exact is None or value<lower_exact:lower_exact=value
        if cursor<1:continue
        # No OPEN, original previous answer or heuristics are used to choose arcs.
        # Every completed node must account for ALL admissible outgoing actions.
        seen+=int(cursor==4)
        for c in 'FR+-'[:cursor]:
            edges+=1
            if not layer.ok(u,c):continue
            valid+=1
            v=next_state(u,c)
            assert v in labels and labels[v][0]<=cost+ns(u[2],c),(u,v,c)
    upper=min(matching)[0] if matching else None
    assert st['upper_ns']==upper and pending==st['open_after'] and seen+pending==len(labels)
    if st['bound_at_stop'] is not None:
        assert lower_exact is not None and st['bound_at_stop']<=lower_exact
    if st['paused']:
        p=st['paused']
        assert labels[tuple(p['state'])]==(p['price'],p['cursor']) and p['next']=='FR+-'[p['cursor']]
    closed=upper is not None and (not pending or lower_exact>=upper)
    ans=item['answer']
    verified=False
    if ans['ok']:
        assert st['certified'] and closed and upper==ans['ns']
        assert labels[tuple(ans['end'])][0]==upper
        proof=layer.replay(start,ans['word'],audit=True)
        assert proof['ok'] and proof['ns']==upper and list(proof['end'])==ans['end']
        assert hit(proof['end'],t) and proof['margin']==ans['margin'] and proof['prior_checks']==ans['prior_checks']
        trace,price,count=independently_walk(list(start),ans['word'])
        assert trace[-1]==ans['end'] and upper==price and count==item['service']['ticks_with_ack']
        verified=True
    else:assert not st['certified']
    return labels,dict(index=item['index'],status=ans['status'],labels=len(labels),complete=seen,
        partial=partial,pending=pending,checked_outgoing=edges,valid_outgoing=valid,
        independent_frontier_min_ns=lower_exact,incumbent_ns=upper,lower_closed=closed,
        independently_proved_and_replayed=verified,labels_improved_since_previous=improved,
        completed_labels_improved_since_previous=reopen)


def verify(folder):
    hashs=frozen()
    seal=read(folder/'verified.json')
    assert seal['hashes']==hashs and seal['protocol']==REG
    facts={}
    assert seal['order']==[n+'.json' for n,_ in pages()]
    for name,path in pages():
        data=json.loads(pin(folder/(name+'.json'),seal['files'][name+'.json']))
        assert data['source_sha256']==sha(path.read_bytes())
        a=data['arms'][SHARED]
        m,_,l,d,*_=prepare(path,'full_grid')
        assert d['ordered']==[q['goal'] for q in a['rows']] and a['root']==list(m.root)
        assert a['evidence']==d['evidence'] and a['setup']['initial_cache']==d['cache_sha']
        # New layer, with no search-time gate entries at all.
        layer=terrain.Layer(m)
        assert not layer.cache
        rows=[]
        prev={}
        clk=clocks()
        cap=PAGE
        for i,r in enumerate(a['rows']):
            assert r['index']==i and r['lower_with_ack']==lower(m.root,tuple(r['goal']))+TICK
            assert r['queried']==(r['lower_with_ack']<=15_000_000_000)
            if not r['queried']:
                assert r['answer']['status']=='lower_time_budget' and 'charge' not in r and 'certificate' not in r
                continue
            assert r['search']['cap_before']==cap
            cap-=r['search']['pops']
            assert cap>=0 and r['search']['cap_after']==cap
            assert r['charge']['requests']<=CAP and r['charge']['requests']==2+r['search']['checked']+r['charge']['forced']
            if r['answer']['ok']:assert r['charge']['forced']==len(r['answer']['word'])+1
            if r['answer']['status']=='work_budget':
                assert r['charge']['requests']==CAP and r['not_admitted']==1
            prev,record=inspect_cut(layer,folder,r,m.root,prev)
            rows.append(record)
        assert PAGE-cap==a['page_spent']
        facts[name]=dict(check_time=time_since(clk),unique_layer_keys=len(layer.cache),rows=rows)
        print(name,'verified',sum(r['independently_proved_and_replayed'] for r in rows),'of',len(rows),flush=True)
    assert sum(len(b['rows']) for b in facts.values())==40
    safe()
    return dict(source=sha((folder/'verified.json').read_bytes()),hashes=hashs,evidence=facts)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('label')
    p.add_argument('--save',action='store_true')
    args=p.parse_args()
    assert re.fullmatch('solo_[0-9]+',args.label)
    audit=verify(BASE/args.label)
    if args.save:dump(BASE/(args.label+'_audit.json'),audit)
