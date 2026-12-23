"""Cross-check the signed joint result against original issued ledgers and cross_read.py.
No simulator, planner, controller or alternate search is run. Only 01 is allowed.
"""
import json, math, hashlib
from pathlib import Path
from collections import Counter
HERE=Path(__file__).resolve().parent
if HERE.name=='closed_runs': HERE=HERE.parents[2]/'evidence/visual/cross391_prep'
E=HERE.parents[1]
S=E/'sim/cross_grid_01'
X=E/'exploration/cross_results_01'
ROOT=Path('/mnt/data/scout_research_20261219/sim77/indoor391_cross01')
ORDER=['frontier_sparse','frontier_grid','rate_grid','rate_sparse']
HASH='60b5f4f571d6af42f9868f4c6ba22df0dc905eb96753575343dcdb28faa29eec'
def sha(b):return hashlib.sha256(b).hexdigest()
def near(a,b):return abs(a-b)<1e-8
def motion(word,h):
    # Single ingress pose on each dispatched page. First segment only.
    c=word[0]
    if c in '+-':return [0,.12 if c=='+' else -.12]
    assert c in 'FR'
    delta=[(1,0),(2,1),(1,1),(1,2)][h%4]
    return [(1 if c=='F' else -1)*min(.06,.04*math.hypot(*delta)),0]
def clock(rows, signed):
    calls={'queries':[a['call'] for r in rows for a in r['results']],
           'endpoint_nomination':[b['nomination'] for r in rows for b in r['batches']]}
    for name in ('refresh','ingest_through_record','plan','final_replay','ingress','remaining','record','ingest'):
        calls[name]=[r['costs'][name] for r in rows]
    times={}
    for name,items in calls.items():
        times[name]={z:sum(it[z] for it in items) for z in ('cpu_ns','wall_ns')}
        for z,n in times[name].items():assert n==signed['clocks'][name][z]['total'],(name,z)
    qu=[a for r in rows for a in r['queries']]
    cnt=signed['counts']
    assert Counter(r['status'] for r in qu)==cnt['statuses']
    assert sum(a['charge']['requests'] for a in qu)==cnt['query_requests']
    assert sum(sum(a['charge']['expanded'].values()) for a in qu)==cnt['expanded']
    assert sum(r['layer']['total']['requests'] for r in rows)==cnt['requests']
    assert len(qu)==cnt['queried'] and sum(a['bootstrap'] for a in qu)==cnt['bootstrap_queries']==8
    assert all(a['charge']['limit']==16384 for a in qu if not a['bootstrap'])
    assert cnt['lower_rejected']==cnt['successor_trials']==cnt['actual_successors_selected']==0
    assert sum(r['post']['proposal_count'] for r in rows if r['post'])==cnt['successor_proposal_pool']
    assert sum(len(r['post']['proposed']) for r in rows if r['post'])==cnt['successor_offered']
    return dict(pages=len(rows),clocks=times,counts=cnt)
def menus(rows,frames,reference):
    decisions={}; sh=reference['shadow_current_menu']
    stats={k:dict(eligible=0,changed=[],same_xy_different_word=[],different_control=[]) for k in ('rate','nearest_ticks')}
    for r,f in zip(rows,frames):
        p=r['post'];v=r['version']
        assert v==f['v'] and bool(p)==f['new_dispatch']
        if not p:continue
        menu=p['menu']; first=menu['first']; sel=p['selected']; chosen=first[sel];h=r['root'][2]
        assert len(menu['ingress'])==1 and p['attempts']==p['verified']==0
        assert p['order'][0]==sel and chosen[1]==f['word']
        assert math.dist([.04*t for t in chosen[0][:2]],f['target'][:2])<1e-8
        def rank(i):
            end,word,margin,ticks,gain=first[i]
            return (-gain*1e9/(ticks*100000000),ticks,-margin,end)
        ok=[i for i,t in enumerate(first) if 0<t[3]<=150 and t[4]>0]
        assert sorted(ok,key=rank)==p['rate_shadow']
        assert sorted(ok,key=lambda i:rank(i)[1:])==p['nearest_ticks_shadow']
        assert set(ok)==set(p['order'])
        actual=motion(chosen[1],h)
        assert math.dist(actual,f['control'])<1e-8
        tests={}
        for typ,tally in stats.items():
            j=p[typ+'_shadow'][0]; alt=first[j]; alt_cmd=motion(alt[1],h)
            tt=next(t for t in sh['controls'] if t['v']==v and t['shadow']==typ)
            different=math.dist(alt_cmd,actual)>1e-8
            assert math.dist(tt['alternative'],alt_cmd)<1e-8 and bool(tt['same_first'])!=different
            if not menu['bootstrap']:
                tally['eligible']+=1
                if j!=sel:
                    tally['changed'].append(v)
                    if chosen[0][:2]==alt[0][:2] and chosen[1]!=alt[1]:tally['same_xy_different_word'].append(v)
                if different:tally['different_control'].append(v)
            tests[typ]=dict(index=j,first_motion=alt_cmd,changed_first=different)
        props=[a['goal'] for b in r['batches'] for a in b['pre']['ports']]
        assert props==[z['goal'] for z in r['results']]
        decisions[v]=dict(bootstrap=menu['bootstrap'],nominations=props,
          outcomes=[t['result']['status'] for t in r['results']],candidates=first,eligible=ok,
          selection=sel,chosen=chosen,actual_pose=f['pose'],actual_target=f['target'],actual_command=f['control'],
          shadow=tests,successor_pool=p['proposal_count'],successor_retained=len(p['proposed']))
    assert stats==sh['summary']
    return decisions,stats
def arm(k,q,d,j):
    b=(X/(k+'.json')).read_bytes()
    assert b==(S/(k+'_review.json')).read_bytes() and sha(b)==d['signed_pairs_sha256'][k]
    single=json.loads(b);a=q['arms'][k];m=a['metrics'];s=a['summary']
    assert single['scored'] and single['arm']==k and single['identity']==q['identity']
    assert single['sidecars'][k]==q['sidecars'][k] and single['arms'][k]==a
    b=(ROOT/k/'planning_order.jsonl').read_bytes()
    assert sha(b)==s['journal_sha256']
    rows=[r['cross'] for r in map(json.loads,b.splitlines()) if r['kind']=='issued']
    f=d['arms'][k]['frames'];z=[t['cells'] for t in f]
    assert len(rows)==len(f)==391 and z==s['observations']['cell_counts'] and z==sorted(z)
    assert not f[-1]['control'] and not f[-1]['arrival'] and f[-1]['path_poses']>1
    twice=sum(u+v for u,v in zip(z,z[1:]))
    assert twice==m['twice_cell_sum'] and m['integral_m2_s']==twice/12500 and z[-1]/625==m['last_m2']
    assert near((twice-780*z[0])/12500,m['since_start_integral_m2_s'])
    for field in ('distance_m','reverse_m','rotation_rad'):assert near(m[field],d['arms'][k]['metrics'][field])
    assert sum(b==a for a,b in zip(z,z[1:]))==m['no_growth']['total_intervals']
    assert sum(abs(t['control'][0])<1e-8 for t in f[:-1])==m['no_translation']['total_intervals']
    assert m['outcomes']['censored']==1 and m['refusals']['total_intervals']==d['arms'][k]['metrics']['refusals']==0
    dc,stats=menus(rows,f,dict(shadow_current_menu=j['shadow_current_menu'][k]))
    assert list(dc)==m['new_dispatch_versions']
    for dp in d['arms'][k]['metrics']['dispatches']:
        v=dp['source_v']; until=dp['through_v']; seg=f[v-1:until-1]
        assert near(sum(max(0,-u['control'][0]) for u in seg),dp['actual_reverse_m'])
        dc[v]['readback']=dp
    out={n:m[n] for n in ('twice_cell_sum','integral_m2_s','since_start_integral_m2_s','initial_m2',
              'last_m2','new_m2','outcomes','refusals','distance_m','reverse_m','retraced_m','rotation_rad')}
    return dict(signed_sha256=sha((X/(k+'.json')).read_bytes()),journal_sha256=sha(b),
        **out,last_cells=z[-1],no_growth_s=m['no_growth']['total_s'],no_translation_s=m['no_translation']['total_s'],
        wall_s=s['elapsed_wall_s'],all_maps=clock(rows,a['cross_summary']['all_maps']),
        source_maps=clock(rows[:-1],a['cross_summary']['source_maps']),decisions=dc,shadow=stats)
def main():
    assert __debug__
    b=(X/'four.json').read_bytes()
    assert b==(S/'four_review.json').read_bytes() and sha(b)==HASH
    q=json.loads(b);c=q['comparison']
    assert q['scored'] and q['arm']=='four' and list(q['arms'])==ORDER
    assert c['registered_order'] and c['same_initial_input'] and all(c['opening'].values())
    assert not c['missing'] and not c['contrast_blockers']
    j=json.loads((X/'joint_01.json').read_bytes()); assert j['independent_sha256']==HASH
    raw=(HERE/'cross_data.json').read_bytes();d=json.loads(raw)
    assert d['source_root']==str(ROOT)
    arms={k:arm(k,q,d,j) for k in ORDER}
    pairs={}
    for name,p in c['pairs'].items():
        l,r=p['left'],p['right']; a,b=arms[l],arms[r]
        assert p['raw_equal_through_control_source'] and p['same_root_through_control_source'] and not p['nomination_contract_violation']
        first=next(x for n,x in d['first_differences'].items() if set(n.split('_vs_'))=={l,r})
        for x,y in [('pose','pose'),('path','path_fork'),('word','word'),('control','changed_control_source'),
                    ('cells','measured_count'),('target','target'),('ht_cdr','ht_cdr'),('odom_cdr','odom_cdr'),('cloud_sha256','cloud')]:
            assert first[x]==p['first_'+y],(name,x,y)
        diff=c['deltas'][name]
        assert (a['twice_cell_sum']-b['twice_cell_sum'])/12500==diff['integral_m2_s']
        assert (a['last_cells']-b['last_cells'])/625==diff['last_m2']
        assert near(a['reverse_m']-b['reverse_m'],diff['reverse_m'])
        if p['same_policy']:
            v=first['path'];u,w=a['decisions'][v],b['decisions'][v]
            assert u['nominations']==w['nominations'] and u['chosen'][0]==w['chosen'][0]
            assert u['actual_pose']==w['actual_pose'] and u['chosen'][1]!=w['chosen'][1]
        pairs[name]=dict(first=p,delta=diff)
    a,b=list(pairs.values())[:2]
    for metric in ('integral_m2_s','last_m2','reverse_m'):
        assert near(b['delta'][metric]-a['delta'][metric],c['interaction'][metric])
    out=dict(schema='signed_cross391_v1',scored=True,registered_order=ORDER,four_sha256=HASH,
        raw_reader_result_sha256=sha(raw),shadow_reference_sha256=sha((X/'joint_01.json').read_bytes()),
        opening=c['opening'],arms=arms,pairs=pairs,interaction=c['interaction'],
        notes=['The two signed joint readers, all four single-arm readers and raw journal hashes match.',
          'All cost totals in nanoseconds except wall_s (recorded elapsed wall seconds). Costs overlap.',
          'Motion units m and rad. Predicted grid cells and shadow choices do not change observed outcomes.',
          '391 receipts, 390 controls per arm. Every last dispatch is censored. One simulation per configuration.'])
    fn=HERE/'cross_join.json'
    fn.write_text(json.dumps(out,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    print(fn,sha(fn.read_bytes()))
if __name__=='__main__':main()
