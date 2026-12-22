"""Adjudicate the registered four independent methods. Read a reference only after that page returns."""
from common import *
from scout_navigation import connect, refine
import argparse


def driven_at(driven,xy):
    x,y=xy
    t=driven.get((x//128,y//128))
    return bool(t is not None and t[y%128,x%128])


class DrivenOnly(Roadmap):
    """Only the intermediate proposal generator changes. The direct terminal injection is untouched."""
    def _nearby(self,u):
        whole=super()._nearby(u)
        return tuple(p for p in whole if driven_at(self.driven,p[:2]))


class Observe(Count):
    """No additional gate calls. Count queries by original memo key, and bypass replays separately."""
    def checking(self,limit):
        self.reset(limit)
        self.forced=0
        self.used=set()
        self.inherited=set()
        self.hits=set()
        self.denials=Counter()
        self.not_admitted=0

    def charge(self):
        try:
            super().charge()
        except work.BudgetExhausted:
            self.not_admitted+=1
            raise

    def check(self,u,c):
        key=(*u[:3],c)
        cached=key in self.cache
        reply=super().check(u,c)
        if cached:
            self.hits.add(key)
            if key not in self.used:
                self.inherited.add(key)
        self.used.add(key)
        if reply[0]!='ok':
            self.denials[reply[0]]+=1
        return reply


def prepare(f,which):
    m,d,driven=restore(f)
    w=clocks()
    measure=tuple(d['measured'])
    bridge,why=E.ingress(m.layer,measure)
    assert why is None and digest(bridge)==digest(d['bridge'])
    graph=Roadmap(m)
    assert m.layer.ok(m.root)
    if d['bootstrap']:
        graph.bootstrap_sites()
    assert not graph.edges and not graph.solution and not graph.previous and not graph.neighbors
    assert cache_hash(m.layer)==d['cache_sha'],(which,d['version'],'cache',len(m.layer.cache))
    # Reconstructed from raw numerical masks. No original plan, chosen goal, historical
    # edge, previous roadmap hint, neighbor list or solution is available here.
    proofs=dict(getattr(graph,'bootstrap_proofs',{}))
    l=object.__new__(Observe)
    l.__dict__.update(m.layer.__dict__)
    l.map=l
    l.cache=m.layer.cache.copy()
    l.checking(None)
    m.layer=l
    if which in METHODS[:2]:
        g=object.__new__(DrivenOnly if which=='driven_only' else Roadmap)
        g.__dict__.update(graph.__dict__)
        g.layer=l
        g.solution,g.edges,g.neighbors,g.previous={},{},{},{}
        g.__dict__.pop('bootstrap_proofs',None)
        g.__dict__.pop('_bootstrap',None)
        if which=='driven_only':
            g.driven=driven
    else:
        g=direct.DirectSearch(m,which,cap=PAGE)
        assert g.remaining==PAGE and g.pending==1
    info=dict(restore_after_deserialization=time_since(w),initial_cache=cache_hash(l),initial_entries=len(l.cache),
              previous=0,edges=0,solutions=0,neighbors=0)
    return m,g,l,d,driven,proofs,bridge,info


def query(which,g,l,port):
    s=g.m.root
    is_direct=which in METHODS[2:]
    l.checking(CAP if is_direct else None)
    n=len(g.queries) if is_direct else 0
    before=len(l.cache)
    before_edges=set(g.edges)
    token=start(l)
    try:
        plan=g.plan(port,start=s,**({} if is_direct else LIMITS))
    except work.BudgetExhausted:
        assert is_direct and l.requests==CAP and l.not_admitted==1
        plan=dict(start=s,goal=port,ok=False,status='work_budget')
    charge=end(l,token)
    info=dict(goal=port,answer=pack(plan),charge=charge,not_admitted=l.not_admitted,
              memo_hit_keys=len(l.hits),memo_hit_positions=len({k[:2] for k in l.hits}),
              inherited_positions=len({k[:2] for k in l.inherited}),memo_keys_read=len(l.used),memo_positions_read=len(set(u[:2] for u in l.used)),
              new_cache=len(l.cache)-before,gate_refusals=dict(l.denials))
    assert info['new_cache']+charge['forced']==charge['fresh']
    assert info['new_cache']<=len(l.used)
    info['memo_keys_inherited']=len(l.used)-info['new_cache']
    assert info['memo_keys_inherited']==len(l.inherited)
    if is_direct:
        assert l.requests<=CAP and g.remaining>=0
        info['search']=g.queries[-1] if len(g.queries)>n else None
        if info['search']:
            assert info['search']['goal']==port and info['search']['remaining_goals']==1
            assert info['search']['requests']==charge['requests']-2
        if plan['ok']:
            assert charge['forced']==len(plan['word'])+1
    else:
        added=[edge for k,edge in g.edges.items() if k not in before_edges]
        assert len(added)==plan['stats']['connected']
        info['local_hybrid_pops']=sum((e['hybrid'] or {}).get('pops',0) for e in added)
        assert info['local_hybrid_pops']<=LIMITS['hybrid_cap']
        info['edges_inherited_on_route']=sum((edge['start'],edge['target']) in before_edges for edge in plan.get('segments',()))
        if not plan['ok']:
            info['causes']=policy._diagnose(g.m,plan)
        assert plan['stats']['astar_pops']<=LIMITS['astar_cap']
        assert plan['stats']['connected']<=LIMITS['max_edges'] and plan['stats']['hybrid_calls']<=1
    return info


def validate(m,driven,bridge,proofs,is_bootstrap,which,entry):
    a=entry['answer']
    t=entry['goal']
    if not a['ok']:
        return
    l=copy(m.layer)
    l.map=l
    l.cache={}
    l.checking(None)
    token=start(l)
    s=m.root
    p=bridge['points'][0]
    assert E.check_motion(l,p,(0.,0.))[0]=='ok'
    for cmd,after in zip(bridge['actions'],bridge['points'][1:]):
        assert E.check_motion(l,p,cmd)[0]=='ok'
        p=E.advance(p,cmd)
        assert p==after
    assert p[3]==s[3] and math.dist(p[:2],terrain.world(s)[:2])<1.e-9 and abs(E.angle(p[2]-T.TH[s[2]]))<1.e-9
    proof=l.replay(s,a['word'],audit=True)
    assert proof['ok'] and hit(proof['end'],t) and proof['end']==a['end'] and a['start']==s
    assert proof['ns']==a['ns'] and proof['margin']==a['margin'] and proof['prior_checks']==a['prior_checks']
    assert any(c in 'FR' for c in a['word'])
    middle=a['waypoints'][1:-1]
    assert a['waypoints'][0]==s and a['waypoints'][-1]==a['end']
    witness=[dict(pose=u,driven=driven_at(driven,u[:2]),direct=u[:2] in m.direct) for u in middle]
    if which=='driven_only':
        assert all(q['driven'] for q in witness)
    points,word=E.render_route(bridge,a)
    readers=set()
    cells=E.swept_cells(points,word,readers)
    assert cells<=l.support and all(key[:2] in l.support and E.centre(key) in l.support for key in readers)
    reason,_,margin=l.gates(readers)
    assert reason=='ok'
    first=motion(bridge['points'][0][:3],points)
    assert E.check_motion(l,bridge['points'][0],first)[0]=='ok'
    boot_ok=True
    if is_bootstrap:
        b=proofs[t[:3]]
        assert b['version']==m.version and b['return_end'][:3]==s[:3]
        onward=l.replay(b['end'],b['next_word'],audit=True)
        back=l.replay(b['end'],b['return_word'],audit=True)
        assert onward['ok'] and onward['end']==b['next_end'] and back['ok'] and back['end']==b['return_end']
        boot_ok=b['end']==a['end'] and b['approach']==a['word']
    entry['audit']=dict(replay=proof,intermediate=witness,body=len(cells),body_sha=digest(sorted(cells)),
        supported=True,prior_only=sum(c not in m.direct for c in cells),direct_undriven=sum(
            c in m.direct and not driven_at(driven,c) for c in cells),directional=len(readers),
        gates_sha=digest(sorted(readers)),margin=margin,first=first,bootstrap_ok=boot_ok,
        unscored_readers=sum(c[:2] not in m.scores for c in readers),
        measured_undriven_intermediate=sum(not z['driven'] and z['direct'] for z in witness),
        validation_charge=end(l,token))
    assert not l.cache


def score(m,entries,bridge,bootstrap):
    # One batch of frontier views; do not recompute these as an inner loop per route.
    before=clocks()
    ingress_ticks,ingress_positions,ingress_ns=PV.ingress(bridge,m.root)
    all_positions=set()
    ready=[]
    for e in entries:
        a=e['answer']
        if not a['ok']:
            continue
        u,ticks,pts=PV.samples(m.root,a['word'])
        assert u==a['end']
        points=(pts|ingress_positions)-{m.root[:2]}
        all_positions.update(points)
        ready.append((e,ticks+ingress_ticks,points))
    if bootstrap:
        all_positions.add(m.root[:2])
    table=PV.views(m,all_positions) if all_positions else {}
    deduct=table[m.root[:2]] if bootstrap else frozenset()
    for e,ticks,pts in ready:
        a=e['answer']
        nominal=a['ns']+TICK
        count=len(PV.union(table,pts)-deduct)
        admitted=nominal<=15_000_000_000 and e['audit']['bootstrap_ok']
        e['service']=dict(nominal_with_ack=nominal,nominal_with_ingress_ack=nominal+ingress_ns,
            ingress_ticks=ingress_ticks,ticks_with_ack=ticks,path_count=count,
            nominal_pass=nominal<=15_000_000_000,policy_first=admitted,ticks_pass=ticks<=150,
            service=admitted and ticks<=150,single_eligible=admitted and ticks<=150 and count>0)
    return time_since(before)


def arm(which,path):
    m,g,l,d,driven,proofs,bridge,setup=prepare(path,which)
    orders=list(map(tuple,d['ordered']))
    records=[]
    for i,port in enumerate(orders):
        bound=lower(m.root,port)+TICK
        if bound>15_000_000_000:
            r=dict(goal=port,answer=dict(ok=False,status='lower_time_budget'))
        else:
            r=query(which,g,l,port)
        r.update(index=i,lower_with_ack=bound,queried='charge' in r)
        records.append(r)
    assert PV.evidence_digest(m)==d['evidence']
    stamp=cache_hash(l)
    for row in records:
        validate(m,driven,bridge,proofs,d['bootstrap'],which,row)
    evaluation=score(m,records,bridge,d['bootstrap'])
    assert PV.evidence_digest(m)==d['evidence'] and cache_hash(l)==stamp
    return dict(method=which,version=m.version,evidence=d['evidence'],root=m.root,setup=setup,
                bootstrap=d['bootstrap'],rows=records,score_time=evaluation,
                cache_after=stamp,layer_entries=len(l.cache),budget_limit=CAP if which in METHODS[2:] else None,
                page_spent=PAGE-g.remaining if which in METHODS[2:] else None)


def check_original(rec,rows):
    queries=[r for r in rows if r['queried']]
    assert len(queries)==len(rec['first'])
    for x,y in zip(queries,rec['first']):
        assert digest(x['goal'])==digest(y['goal']) and digest(x['answer'])==digest(y['answer'])
        for k in ('requests','fresh','forced','cache_hits'):
            assert x['charge'][k]==y['charge'][k],(k,x,y)
    menu=rec['original_choice']['route_audit']['menu'] if rec['original_choice'] else rec['study']['denied_menu']
    original=[[q['answer']['end'],q['answer']['word'],q['answer']['margin'],q['service']['ticks_with_ack'],q['service']['path_count']]
              for q in rows if q.get('service',{}).get('policy_first')]
    assert digest(original)==digest(menu['first']),(original,menu['first'])
    assert digest([x['goal'] for x in rows])==digest(menu['ports'])
    assert digest(menu)==rec['study']['menu_sha256']
    return dict(reference_queries=len(queries),nominations=len(rows),complete_original_match=True,
                replayed_first=len(original),historical_caches_empty=True)


def run(cold,folder):
    safe()
    parents=read(cold/'verified.json')
    for f,h in read(cold/'sources.json').items():
        assert sha((HERE/f).read_bytes())==h
    pins={}
    for tag,case in CASES.items():
        base=cold/tag
        verified=read(base/'verified.json')
        assert verified==parents[tag] and verified['chain']==case['chain']
        for page in verified['pages']:
            v=page['v']
            assert v in case['targets']
            m=page['map']
            path=base/m['name']
            assert sha(path.read_bytes())==m['sha256']
            outcomes={}
            for which in METHODS:
                a=arm(which,path)
                assert a['version']==v
                outcomes[which]=a
                print(tag,v,which,Counter(z['answer']['status'] for z in a['rows']),flush=True)
            # First use of original answers for the comparison process.
            rec=json.loads(pin(base/page['record'],page['sha256']))
            check=check_original(rec,outcomes['roadmap']['rows'])
            for a in outcomes.values():
                assert a['evidence']==rec['study']['evidence_sha256']
                assert digest([r['goal'] for r in a['rows']])==digest(rec['final_menu']['ports'])
                assert a['setup']['initial_cache']==rec['batches'][-1]['input_cache_sha']
            f=folder/f'{tag}_v{v}.json'
            dump(f,dict(arms=outcomes,checks=check,original=page['sha256']))
            pins[f.name]=sha(f.read_bytes())
    assert len(pins)==6
    safe()
    dump(folder/'verified.json',dict(files=pins,cold=sha((cold/'verified.json').read_bytes()),
            protocol=REGISTER,script=sha(Path(__file__).read_bytes()),inputs=EXPECTED))


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('cold')
    p.add_argument('label')
    args=p.parse_args()
    assert re.fullmatch('cold_[0-9]+',args.cold) and re.fullmatch('four_[0-9]+',args.label)
    assert (OUT/args.cold/'verified.json').is_file()
    folder=OUT/args.label
    folder.mkdir()
    run(OUT/args.cold,folder)
