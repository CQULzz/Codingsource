"""Reconcile counted frame receipts after computation. All times in nanoseconds."""
from collections import Counter
import json
from deploy import ARMS,OUT,HERE,keep,load,digest


def frame(row):
    work=row['action_work']
    obs=row['planar_account']
    n,f=work['requests'],work['fresh']
    assert 0<=f<=n<=work['limit']==16384
    assert obs['attempted']==n+obs['slice_denied']+obs['frame_denied']
    assert obs['cache_hits']==n-f and obs['frame_denied']==int(row['status']=='work_budget')
    assert not obs['frame_denied'] or n==16384
    total=Counter(admitted=n,fresh=f,**{k:obs[k] for k in ('attempted','cache_hits','slice_denied','frame_denied')})
    def add(stage,values):
        for name,value in values.items():
            assert type(value) is int and value>=0, (stage,name,value)
            total[stage+'_'+name]+=value
    add('ingest',obs['ingest'])
    if obs['plan'] is None:
        assert not row['ok'] and row['status']=='work_budget' and 'direct_search' not in row
        total.update(maintenance=n,maintenance_fresh=f,missing_plan_clock=1)
        return total
    add('plan',obs['plan'])
    total.update(maintenance=work['maintenance'],maintenance_fresh=work['maintenance_fresh'])
    direct=row['direct_search']
    assert direct['search']==row['search_profile'] in ARMS
    queries=direct['queries']
    assert len(queries)==len(obs['by_query'])
    assert direct['expansion_cap']==200000 and 0<=direct['spent']<=200000
    assert direct['spent']==sum(q['pops'] for q in queries)
    assert len([q for q in queries if 'scalar' in q['stages']])==direct['scalar_builds']+direct['scalar_reuses']
    assert direct['scalar_builds']==int(obs['edt'] is not None)
    if obs['edt'] is not None:
        add('edt',obs['edt'])
        for k in ('wall_ns','cpu_ns'):
            assert obs['edt'][k]<=direct['scalar_'+k]
    total.update(scalar_builds=direct['scalar_builds'],scalar_reuses=direct['scalar_reuses'],
                 build_cpu_ns=direct['scalar_cpu_ns'],build_wall_ns=direct['scalar_wall_ns'],
                 astar_expanded=direct['spent'],queries=len(queries))
    for name,entry in direct['common_stages'].items():
        add(name,entry)
    for q,more in zip(queries,obs['by_query']):
        for name,stage in q['stages'].items():
            add(name,stage)
        for key in ('requests','fresh'):
            assert sum(block[key] for block in q['stages'].values())==q[key]
        total['query_status_'+q['status']]+=1
        total['astar_heap_pops']+=q.get('heap_pops',0)
        total['astar_generated']+=more.get('generated',0)
        if 'sight_work' in q:
            add('post',q['sight_work'])
        if 'dp' in more:
            dp=more['dp']
            assert dp['offers']==dp['started']+dp['dominated']+dp['pending']
            assert dp['started']==dp['passed']+dp['denied']+dp['interrupted']
            assert dp['interrupted'] in (0,1)
            if dp['pending'] or dp['interrupted']:
                assert q['status'] in ('candidate_budget','work_budget')
            add('dp',dp)
        if 'reproduced_xy_sha256' in more:
            assert q['xy_sha256']==more['reproduced_xy_sha256']
        if q['status']=='verified':
            assert 'reproduced_xy_sha256' in more
            assert q['stages']['forced_replay']['requests']==len(q['word'])+1
            assert q['stages']['forced_replay']['fresh']==len(q['word'])+1
    assert total['post_pairs']==direct['sight_pairs']<=200000
    assert total['post_atoms']==direct['sight_atoms']<=2000000
    assert total['query_status_candidate_budget']==obs['slice_denied']
    # Query and common block scopes are disjoint. Carry checks, exit replay and
    # successor validation outside those scopes are deliberately retained here.
    for key,maintenance in [('requests','maintenance'),('fresh','maintenance_fresh')]:
        remainder=work[key]-work[maintenance]-sum(q[key] for q in queries)-sum(
                    x[key] for x in direct['common_stages'].values())
        assert remainder>=0
        total['outside_'+key]=remainder
    assert total['outside_fresh']<=total['outside_requests']
    return total


def collect(rows,arm):
    totals=Counter()
    by_frame={}
    for i,row in enumerate(rows,1):
        assert row['version']==i and row['stamp_ns']==i*100000000 and row['search_profile']==arm
        one=frame(row)
        by_frame[str(i)]=dict(one)
        totals.update(one)
    return dict(arm=arm,frames=len(by_frame),totals=dict(totals),by_frame=by_frame)


def verify_cpu(folder):
    due=load(folder/'pass.json')
    assert due['script']==digest(HERE/'cpu_check.py')
    assert due['deployment']==digest(OUT/'deployment.json')
    checks={}
    for arm in ARMS:
        f=folder/(arm+'.jsonl')
        ev=due['arms'][arm]
        assert digest(f)==ev['counted_report_sha256'] and ev['all_decisions_match']
        rows=[json.loads(z) for z in f.read_bytes().splitlines()]
        assert len(rows)==ev['reports']==ev['first_control_difference']
        checks[arm]=collect(rows,arm)
    return checks


if __name__=='__main__':
    costs=verify_cpu(OUT/'cpu_01')
    keep(OUT/'cpu_01/work.json',costs)
    for arm,record in costs.items():
        print(arm,record['totals'])
