"""Offline observer inventory. A published map or a controller receipt never fills a missing observer row."""
from collections import Counter,defaultdict
from hashlib import sha256
from pathlib import Path
import json

ROOT=Path(__file__).resolve().parent.parent/'frontier01'
TRIAL=Path(json.loads((ROOT/'location.json').read_bytes())['trial'])
TICK=100000000
MARKERS={'roadmap','exploration_targets'}
STREAMS={'points','odom','ht','elevation','untraversed','goal','path','global_path','navigation_status','execution_status'}


def inspect(policy):
    folder=TRIAL/policy
    briefing=json.loads((ROOT/policy/'brief.json').read_bytes())
    files={n:sha256((folder/n).read_bytes()).hexdigest() for n in ['audit.jsonl','feedback/trajectory.jsonl','launch.log']}
    assert all(briefing['hashes'][f]==files[f] for f in ('audit.jsonl','feedback/trajectory.jsonl'))
    rows=list(map(json.loads,(folder/'audit.jsonl').read_bytes().splitlines()))
    trace=list(map(json.loads,(folder/'feedback/trajectory.jsonl').read_bytes().splitlines()))
    versioned=defaultdict(Counter)
    unbound=Counter()
    nav={}
    for item in rows:
        topic=item['topic']
        assert 'error' not in item
        payload=item.get('result',item)
        if topic in MARKERS:
            assert 'stamp_ns' not in payload
            unbound[topic]+=1
            continue
        assert topic in STREAMS,topic
        tick,delta=divmod(payload['stamp_ns'],TICK)
        assert not delta and 1<=tick<=390
        versioned[topic][tick]+=1
        if topic=='navigation_status':
            assert tick==payload['version'] and tick not in nav
            nav[tick]=payload
    assert set(versioned)==STREAMS and set(unbound)==MARKERS and len(trace)==390
    publication={}
    for line in (folder/'launch.log').read_text().splitlines():
        if '[scout_perception]' in line and '"process_publish_ms":' in line:
            p=json.loads(line[line.index('{'):])
            assert p['frame']*TICK==p['ns'] and p['frame'] not in publication
            publication[p['frame']]=p
    assert sorted(publication)==list(range(1,390)) and sorted(nav)==list(range(1,390))
    for v,(q,r) in enumerate(zip(trace,trace[1:]),1):
        assert q['stamp_ns']==r['nav_ack_ns']==nav[v]['stamp_ns']==TICK*v
        assert r['source_version']==v and r['source_status']==nav[v]
        assert q['points']==publication[v]['points']
        assert nav[v]['map_ns']==TICK*v and nav[v]['ok']
    area=sum(nav[v]['measured_cells']+nav[v+1]['measured_cells'] for v in range(1,389))/12500
    assert abs(area-briefing['whole']['measured_auc_m2s'])<1e-8
    stat={k:dict(rows=sum(c.values()),unique_stamps=len(c),missing_from_1_to_390=sorted(set(range(1,391))-set(c)),
                 multiplicity=dict(Counter(c.values())),rows_at_390=c[390]) for k,c in sorted(versioned.items())}
    return dict(files=files,observer_rows=len(rows),stamped=stat,rows_without_simulation_stamp=dict(unbound),
        control_versions=[1,389],complete_controller_receipts=389,identical_navigation_observer_results=389,
        perception_publish_reports=len(publication),controller_measured_auc_m2s=area,
        v321=dict(independent_ht_rows=versioned['ht'][321],publish_log=publication[321],
                  navigation_status_rows=versioned['navigation_status'][321],source_version=trace[321]['source_version'],
                  next_entity_stamp_ns=trace[321]['stamp_ns'],controller_ack_ns=trace[321]['nav_ack_ns'],
                  measured_cells=nav[321]['measured_cells'],measured_m2=nav[321]['measured_m2']),
        v390=dict(trajectory_stamp_ns=trace[-1]['stamp_ns'],consumed_source_version=trace[-1]['source_version'],
                  consumed_stamp_ns=trace[-1]['nav_ack_ns'],observer_execution_rows=versioned['execution_status'][390]))


if __name__=='__main__':
    print(json.dumps({name:inspect(name) for name in ('frontier_nearest_ticks','pair_path_ticks')},indent=2,allow_nan=False))
