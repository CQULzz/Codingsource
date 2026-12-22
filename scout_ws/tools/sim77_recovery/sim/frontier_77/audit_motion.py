"""Independent read-only timing, control and cloud comparison of a frozen 390-readback pair."""
import hashlib
import json
import math
from collections import Counter
from pathlib import Path

HERE=Path(__file__).resolve().parent
SUMMARY=HERE.parent/'frontier01'
POLICIES=('frontier_nearest_ticks','pair_path_ticks')
DT=100000000


def read(path):
    return json.loads(path.read_bytes())


def digest(data):
    return hashlib.sha256(json.dumps(data,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def inspect(root,policy):
    arm=root/policy
    report=read(SUMMARY/policy/'brief.json')
    for name,sha in report['hashes'].items():
        assert hashlib.sha256((arm/name).read_bytes()).hexdigest()==sha,name
    assert read(arm/'released.json')==read(SUMMARY/policy/'released.json')
    tr=list(map(json.loads,(arm/'feedback/trajectory.jsonl').read_bytes().splitlines()))
    assert len(tr)==390
    nav=[q['source_status'] for q in tr[1:]]
    support=Counter()
    yaw_errors=[]
    observed={}
    for v,(q,r,n) in enumerate(zip(tr,tr[1:],nav),1):
        assert q['stamp_ns']==r['nav_ack_ns']==r['source_plan_ns']==n['stamp_ns']==v*DT
        assert n['version']==r['source_version']==v
        assert math.dist(q['odom_xyyaw'][:2],n['measured_pose'][:2])<1e-6
        assert abs(math.remainder(q['yaw']-n['measured_pose'][2],math.tau))<1e-6
        assert n['ok'] or r['signed_m']==r['turn_rad']==0.
        er=abs(math.remainder(q['yaw']+r['turn_rad']-r['yaw'],math.tau))
        yaw_errors.append(er)
        assert er<1e-6
        for k in ('hard','unsupported','expired_prior','prior','measured'):
            support[k]+=int(n['executed_'+k+'_cells']>0)
        if n['decision_version']==v:
            observed[v]=dict(aim=n['target'],word=n['word'],bootstrap=n['bootstrap'],
                             start_pose=q['odom_xyyaw'],scan=q['cloud_sha256'],stamp_ns=q['stamp_ns'])
    assert tr[-1]['stamp_ns']==390*DT
    return tr,nav,dict(support_frames=support,max_turn_error_rad=max(yaw_errors),selections=observed,
              fresh_source_acks=len(nav),last_ack_ns=tr[-1]['nav_ack_ns'],last_entity_ns=tr[-1]['stamp_ns'],
              last_coverage_m2=nav[-1]['measured_m2'],last_pose=tr[-1]['odom_xyyaw'])


def main():
    root=Path(read(SUMMARY/'location.json')['trial'])
    cross=read(SUMMARY/'comparison.json')
    assert cross['complete'] and cross['all_sweeps_passed']
    (a,x,left),(b,y,right)=[inspect(root,p) for p in POLICIES]
    def first(k,p,q):
        return next((v for v,(r,s) in enumerate(zip(p,q),1) if r.get(k)!=s.get(k)),None)
    first_action={k:first(k,x,y) for k in ('word','target','measured_pose','measured_cells','scored','grid_root')}
    first_entity={k:first(k,a,b) for k in ('odom_xyyaw','turn_rad','signed_m','cloud_sha256','points','state')}
    dispatch=first_action['word']
    differing=min(v for v in (first_entity['turn_rad'],first_entity['signed_m']) if v is not None)
    source=differing-1
    assert dispatch==cross['first_dispatch_fork'] and min(v for v in first_entity.values() if v)==cross['first_observation_difference']
    common=first_entity['cloud_sha256']-1
    def inputs(tr):
        return [[q[k] for k in ('stamp_ns','cloud_sha256','points','odom_xyyaw','turn_rad','signed_m')] for q in tr[:common]]
    assert inputs(a)==inputs(b)
    for tr,n,review in ((a,x,left),(b,y,right)):
        review['first_different_control']=dict(version=source,word=n[source-1]['word'],
          readback={k:tr[source][k] for k in ('source_version','stamp_ns','signed_m','turn_rad','cloud_sha256','points','odom_xyyaw')})
    print(json.dumps(dict(first_nav=first_action,first_entity=first_entity,first_control_source=source,
             common_cloud_motion_prefix=common,prefix_sha256=digest(inputs(a)),arms=dict(zip(POLICIES,(left,right))),
             scope='Only saved per-scan data digests and sampled states are paired. No raw HT bytes in this study. Each k command leads to entity k+1.'),indent=2,allow_nan=False))


if __name__=='__main__':
    main()
