"""Offline, no simulator. Run both archived validators on two genuine historical poses."""
from trial import validate, sha, HERE, POLICIES
from frontier_study import validate_frontier, selection
from scout_navigation.engine import Engine
from sim_snapshots import observations
from traditional_audit import inspect_boundary
import json

source=HERE.parent/'indoor_raw01/observations/observations_0.db3'
meta=validate()
events=[]
for version in (1,10):
    branches={p:Engine(mode='exploration',sim_prior=True,policy=p) for p in POLICIES}
    for i,args in enumerate(observations(source),1):
        assert args[0]['ns']==i*100000000
        for engine in branches.values():
            engine.ingest(*args)
        if i==version:
            break
    assert i==version
    comps=inspect_boundary(branches[POLICIES[0]].mission)
    arms={}
    for arm,e in branches.items():
        d=json.loads(json.dumps(e.plan(),allow_nan=False))
        assert d['version']==version and d['decision_version']==version
        data=validate_frontier(d) if arm==POLICIES[0] else selection(d,arm)
        entry={k:data[k] for k in ('end','evidence_sha256','menu_sha256')}
        entry.update(word=d['word'],pose=d['measured_pose'],bootstrap=d['bootstrap'],measured_cells=d['measured_cells'],
            nominal_ticks=d['exploration_choice']['ns']//100000000,first_poses=d['exploration_candidates'],
            trials=d['continuation_trials'],frontier=d['exploration_choice'].get('frontier'))
        arms[arm]=entry
    assert len({v['evidence_sha256'] for v in arms.values()})==1
    assert len({v['measured_cells'] for v in arms.values()})==1
    assert all(v['nominal_ticks']<=150 for v in arms.values())
    if version==1:
        assert all(v['bootstrap'] for v in arms.values()) and len({v['word'] for v in arms.values()})==1
    if version==10:
        assert arms[POLICIES[0]]['frontier'] and not arms[POLICIES[0]]['bootstrap']
    events.append(dict(frame=version,regions=len(comps),arms=arms))
print(json.dumps(dict(scope='Offline validators only. Two independent proposals on previous recorded Indoor observations. No new execution.',input=str(source),
    db_sha256=sha(source),identity=meta,events=events),indent=2,allow_nan=False))
