"""Run one gated arm of the frozen frontier study. All other commands are offline."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parent
STUDY=HERE.parents[1]/'exploration/frontier_study'
BUILD=STUDY/'build_frozen'
SCRIPTS=BUILD/'src/scout_exploration/test'
ENTRY=SCRIPTS/'frontier_study.py'
sys.path.insert(0,str(SCRIPTS))
sys.path.insert(0,str(HERE.parent/'door_followup'))
sys.path.insert(0,str(HERE.parent/'door_sensor'))
from release import confirm
from archive import output_parent,DEFAULT
from frontier_study import POLICIES, FRONTIER, read_arm, audit, sha, verify
STUDY_SHA='6dac995c9d8af844dd4c3b80131effdd482cfd69e341c3ba56e222323ee937ec'
INSTALL_SHA='77f6b1160a9cec8d8f21f7dfbcb50edf5a763f1e57e298865dd8320a61b3bf0e'
MESH='0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
LOCK=Path('/tmp/scout77dev/study39/sim77.lock')


def read(path):
    return json.loads(path.read_bytes())


def publish(path,obj):
    if path.exists():
        assert read(path)==obj,str(path)
        return
    with path.open('x') as f:
        json.dump(obj,f,indent=2,allow_nan=False)
        f.write('\n')


def validate():
    if os.getenv('ROS_DOMAIN_ID')!='77' or os.getenv('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DISCOVERY_SERVER'):
        raise ValueError('Expected domain 77 and localhost only')
    assert sha(STUDY/'study.json')==STUDY_SHA
    assert verify(STUDY,False,protocol=FRONTIER)==read(STUDY/'verified.json')
    identity=verify(STUDY,True,protocol=FRONTIER)
    assert identity==read(STUDY/'checked.json') and identity['install_sha256']==INSTALL_SHA
    assert (BUILD/'sim77.lock').is_file()
    assert POLICIES==('frontier_nearest_ticks','pair_path_ticks')
    return identity


def quiet():
    import rclpy
    rclpy.init(args=[])
    m=rclpy.create_node('scout_sim_frontier_prelaunch_check')
    try:
        until=time.monotonic()+2.
        while time.monotonic()<until:
            rclpy.spin_once(m,timeout_sec=.1)
            if any(m.count_publishers(t) for t in ('/clock','/scout/path','/scout/odom','/scout/ht','/scout/navigation_status')):
                raise RuntimeError('Existing publishers in domain 77')
    finally:
        m.destroy_node()
        rclpy.try_shutdown()


def verify_release(trial,local,arm):
    src=trial/arm
    if (src/'released.json').is_file():
        record=read(src/'released.json')
        assert record['GPU_use_released'] and record['owned_simulations_running']==0
    else:
        record=confirm(src)
        publish(src/'released.json',record)
    publish(local/arm/'released.json',record)
    return record


def inspect_arm(trial,local,arm):
    d=trial/arm
    local_arm=local/arm
    verify_release(trial,local,arm)
    for item in ('build.json','cmd.json','result.json','sweep.json'):
        publish(local_arm/item,read(d/item))
    run=read_arm(trial,arm,STUDY_SHA)
    if run['build']!=dict(read(STUDY/'checked.json'),policy=arm):
        raise ValueError('Installation differs from the frozen study')
    assert run['mesh']==MESH and run['sweep_ok']
    analysis=audit(STUDY,trial)
    if arm not in analysis['runs']:
        raise ValueError(analysis['unavailable'])
    review=analysis['runs'][arm]
    tr,nav=run['track'],run['nav']
    assert len(tr)==390 and len(nav)==389
    outside=[]
    max_error=0.
    for i,(p,q,r) in enumerate(zip(tr,tr[1:],nav),1):
        c,s=math.cos(p['yaw']),math.sin(p['yaw'])
        max_error=max(max_error,math.hypot(p['x']+q['signed_m']*c-q['x'],p['y']+q['signed_m']*s-q['y']))
        near=math.hypot(max(0.,abs(c*p['x']+s*p['y'])-.465),max(0.,abs(c*p['y']-s*p['x'])-.35))
        if near>3.+1.e-9:
            outside.append((i,r['executed_support_cells']>0 and r['executed_support_cells']==r['executed_measured_cells']
                and not any(r['executed_'+k+'_cells'] for k in ('prior','unsupported','hard','expired_prior'))))
    area=sum(p['measured_cells']+q['measured_cells'] for p,q in zip(nav,nav[1:]))/12500.
    assert max_error<1.e-6 and abs(area-review['whole']['measured_auc_m2s'])<1.e-7
    fresh=[q for q in nav if q.get('decision_version')==q['version']]
    report=dict(arm=arm,entities=len(tr),reports=len(nav),last_pose=tr[-1]['odom_xyyaw'],
        decision_versions=[q['version'] for q in review['selections']],missed_decisions=review['missed_decisions'],
        observer_missing=run['observer_missing'],rejected=[r['version'] for r in nav if not r['ok']],
        first_full_body_outside=outside[0][0] if outside else None,outside_frames=len(outside),
        all_measured_outside=sum(ok for _,ok in outside),max_motion_error_m=max_error,
        decision_ms_median=statistics.median(q['planner_ms'] for q in fresh) if fresh else None,
        elapsed_wall_s=run['elapsed_wall_s'],sweep_ok=run['sweep_ok'],whole=review['whole'],hashes=run['hashes'])
    publish(local_arm/'review.json',review)
    publish(local_arm/'brief.json',report)
    return report


def execute(trial,local,arm):
    identity=validate()
    LOCK.parent.mkdir(exist_ok=True,parents=True)
    with LOCK.open('a') as lock:
        fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        if arm==POLICIES[0]:
            if trial.exists() or local.exists() or trial.is_symlink() or local.is_symlink():
                raise FileExistsError('A new, unused trial root is required')
        else:
            prior=POLICIES[0]
            assert read(local/'location.json')['trial']==str(trial)
            assert read(local/prior/'run_status.json')['rc']==0
            inspect_arm(trial,local,prior)
        if (trial/arm).exists() or (local/arm).exists():
            raise FileExistsError(arm)
        quiet()
        if arm==POLICIES[0]:
            trial.mkdir(parents=True)
            local.mkdir()
            publish(local/'location.json',dict(trial=str(trial),study=str(STUDY),entry=str(ENTRY),**identity))
        (local/arm).mkdir()
        env=dict(os.environ,SCOUT_CACHE_DIR=str(trial/'cache'),ROS_HOME=str(trial/'ros'),ROS_LOG_DIR=str(trial/'ros/log'))
        proc=subprocess.run([sys.executable,'-B',str(ENTRY),'run',str(STUDY),str(trial),arm],env=env)
        publish(local/arm/'run_status.json',dict(rc=proc.returncode))
        if (trial/arm/'launch.log').is_file():
            release=verify_release(trial,local,arm)
            print('Released',release['confirmed_pids'],flush=True)
        if proc.returncode:
            raise SystemExit(proc.returncode)
        print(json.dumps(inspect_arm(trial,local,arm),indent=2),flush=True)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('mode',choices=('preflight','run','inspect','compare'))
    p.add_argument('arm',nargs='?',choices=POLICIES)
    p.add_argument('--output-root',type=Path,default=DEFAULT)
    p.add_argument('--label',default='frontier01')
    args=p.parse_args()
    if not args.label.isalnum() or not args.label.startswith('frontier'):
        raise ValueError('Expected a new frontier label')
    trial=output_parent(args.output_root)/args.label
    local=HERE.parent/args.label
    if trial.is_symlink() or local.is_symlink():
        raise ValueError('Do not follow an experiment symlink')
    if args.mode=='preflight':
        print(json.dumps(dict(identity=validate(),protocol=FRONTIER,entry=str(ENTRY),ready=True,
            planned_trial=str(trial),existing_trial=trial.exists() or local.exists()),indent=2))
    elif args.mode=='compare':
        assert read(local/'location.json')['trial']==str(trial)
        analysis=audit(STUDY,trial)
        print(json.dumps(analysis,indent=2))
        if not analysis['complete'] or not analysis['all_sweeps_passed']:
            raise SystemExit(1)
        publish(local/'comparison.json',analysis)
    elif not args.arm:
        p.error('arm required')
    elif args.mode=='run':
        execute(trial,local,args.arm)
    else:
        print(json.dumps(inspect_arm(trial,local,args.arm),indent=2))


if __name__=='__main__':
    main()
