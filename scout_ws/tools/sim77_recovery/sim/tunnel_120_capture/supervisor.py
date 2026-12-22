"""Bounded local study. Only the explicit run command from a checked study starts ROS."""
from argparse import ArgumentParser
from collections import Counter
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
import traceback

from budget import TICK, require, file_hash, save_once
from packet_store import PacketStore, TOPICS, EXEC, ACTIONS, verify_store, iter_commands
from trial_order import verify_chain

HERE=Path(__file__).resolve().parent
BUILD=HERE.parent
VOLUME=Path('/mnt/data/scout_research_20261219/sim77')
LOCK=Path('/tmp/scout77dev/study39/sim77.lock')
GIB=2**30


def read(p):
    return json.loads(p.read_bytes())


def lines(p):
    return list(map(json.loads,p.read_bytes().splitlines()))


def release(root):
    """Bind clean shutdown lines to the exact children of this launch."""
    started,exited={},{}
    for line in (root/'launch.log').read_text(errors='replace').splitlines():
        for token,dct in [('process started with pid',started),('process has finished cleanly',exited)]:
            if token not in line:
                continue
            m=re.search(r'\[(execute_path\.py|perception|planner|audit|gzserver)-\d+\]: .*?\[(?:pid )?(\d+)\]',line)
            if m:
                k,pid=m.groups()
                require(k not in dct,'duplicate process record')
                dct[k]=int(pid)
    require(set(started)=={'gzserver','execute_path.py','perception','planner','audit'} and started==exited
            and not any(Path('/proc',str(pid)).exists() for pid in started.values()),
            f'unconfirmed cleanup: {started} vs {exited}')
    return dict(domain=77,GPU_use_released=True,owned_simulations_running=0,confirmed_pids=started,
                checked_at=datetime.now().astimezone().isoformat())


def seal(root, count, policy, bridge=None):
    from check_receipts import verify_receipts
    feedback=root/'feedback'
    packets=verify_store(root,count)
    require(not packets['missing_actions_ns'],'action archive incomplete')
    receipt=verify_receipts(root,count)
    require(receipt['complete'] and receipt['ok'],'controller receipt verification failed')
    term=read(feedback/'terminal.json')
    nav=[r for _,r,_ in iter_commands(root)]
    sent=lines(feedback/'published_feedback.jsonl')
    frames=read(root/'rejection_cdr.json')['frames']
    journal=bridge.out/'receipts.jsonl' if bridge else root/'planning_order.jsonl'
    if bridge:
        require(count==391 and policy=='tare','incorrect bridge experiment')
        chain=bridge.check.verify_bridge(bridge.out,root,count,frames,nav,sent)
    else:
        chain=verify_chain(journal,count,policy,frames,nav,sent)
    for p in (journal,root/'cmd.json',root/'build.json'):
        with p.open('rb') as f:
            os.fsync(f.fileno())
    proof=dict(complete=True,session=term['session'],terminal_sha256=file_hash(feedback/'terminal.json'),
            trajectory_sha256=file_hash(feedback/'trajectory.jsonl'),journal_sha256=file_hash(journal),
            feedback_sha256=file_hash(feedback/'published_feedback.jsonl'),files=packets['files'],
            archive=packets,controller=receipt,chain=chain)
    require(term['trajectory_sha256']==proof['trajectory_sha256'] and
            term['published_feedback_sha256']==proof['feedback_sha256'],'terminal evidence changed')
    save_once(feedback/'seal.json',proof)
    return proof


def study(study_path):
    require(HERE.name=='instrumentation' and (BUILD/'install').is_dir(),'use only the frozen installation')
    sys.path.insert(0,str(BUILD/'src/scout_exploration/test'))
    import tunnel_study as spec
    require(spec.ROOT==BUILD and spec.OBSERVATIONS==1201,'invalid study root or frame budget')
    require(os.getenv('ROS_DOMAIN_ID')=='77' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
        and os.getenv('RMW_IMPLEMENTATION')=='rmw_cyclonedds_cpp' and not os.getenv('ROS_DISCOVERY_SERVER'),
        'requires local simulator on domain 77')
    require(Path(os.getenv('SCOUT_ASSETS',spec.ASSETS)).resolve()==spec.ASSETS,'different scene assets')
    identity=spec.verify(study_path,installed=True)
    require(read(study_path/'checked.json')==identity,'unapproved or changed installation')
    return spec,identity


def close_process(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=40)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(timeout=15)


def collect(root, cmd, env, count, policy, node, ros, *, bridge=None):
    from grid_map_msgs.msg import GridMap
    from nav_msgs.msg import Odometry, Path as Route
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile,DurabilityPolicy
    qos=QoSProfile(depth=24,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rec=PacketStore(root,count)
    sizes=Counter()
    def tap(topic,b):
        sizes[topic]+=1
        rec.push(topic,b)
    types=[GridMap,Odometry,String,Route,String,String]
    for k,kind in zip(TOPICS,types):
        node.create_subscription(kind,k,lambda raw,t=k:tap(t,raw),qos,raw=True)
    start=progress=space_check=time.monotonic()
    feedback=root/'feedback'
    journal=bridge.out/'receipts.jsonl' if bridge else root/'planning_order.jsonl'
    trace=feedback/'trajectory.jsonl'
    stop=feedback/'terminal.json'
    cursor=sample=0
    proc=None
    proof=None
    reason='launch_exited_before_terminal_receipt'
    error=None
    with (root/'launch.log').open('xb') as log:
        try:
            proc=subprocess.Popen(cmd,cwd=BUILD,stdout=log,stderr=subprocess.STDOUT,
                                  start_new_session=True,env=env)
            while proc.poll() is None:
                ros.spin_once(node,timeout_sec=.05)
                now=time.monotonic()
                require(now-progress<300.,'no entity progress for 300 wall seconds')
                if now-space_check>=5.:
                    require(shutil.disk_usage(root).free>=2*GIB,'insufficient disk reserve')
                    space_check=now
                if trace.is_file():
                    with trace.open('rb') as f:
                        f.seek(cursor)
                        for b in f:
                            if not b.endswith(b'\n'):
                                break
                            cursor+=len(b)
                            sample+=1
                            r=json.loads(b)
                            require(sample<=count and r['stamp_ns']==sample*TICK,'entity overrun or gap')
                            progress=time.monotonic()
                            if sample%30==0 or sample==count:
                                print(policy,sample,r['odom_xyyaw'],r['state'],flush=True)
                if stop.exists():
                    # Drain all published data, including all same-stamp execution reports.
                    target=len(lines(feedback/'published_feedback.jsonl'))
                    end=time.monotonic()+30.
                    while time.monotonic()<end and not rec.error:
                        bridged=not bridge or (bridge.out/'terminal.json').is_file()
                        if bridged and rec.ready() and sizes[EXEC]==target and sizes[ACTIONS]==count:
                            break
                        ros.spin_once(node,timeout_sec=.025)
                    require(len(lines(trace))==count,'terminal receipt before last readback')
                    sample=len(lines(trace))
                    stats=rec.close()
                    require(stats['complete'] and sizes[EXEC]==target and sizes[ACTIONS]==count,
                            'incomplete observation or command archive')
                    proof=seal(root,count,policy,bridge)
                    proc.wait(timeout=65.)
                    closed=read(feedback/'closed.json')
                    require(closed['session']==proof['session'] and closed['locked'] is True
                            and closed['published_steps']==count and closed['stamp_ns']==count*TICK
                            and closed['seal_sha256']==file_hash(feedback/'seal.json')
                            and file_hash(trace)==proof['trajectory_sha256']
                            and file_hash(journal)==proof['journal_sha256'],
                            'seal changed during shutdown')
                    reason='terminal_receipt_sealed'
                    break
        except (Exception,KeyboardInterrupt) as exc:
            reason='interrupted' if isinstance(exc,KeyboardInterrupt) else 'incomplete'
            error=f'{type(exc).__name__}: {exc}'
            traceback.print_exc()
        finally:
            if proc:
                close_process(proc)
            stats=rec.close()
            save_once(root/'capture.json',stats)
            result=dict(reason=reason,error=error,elapsed_wall_s=time.monotonic()-start,entity_frames_at_stop=sample,
                        rc=proc.returncode if proc else None,terminal_verified=reason=='terminal_receipt_sealed',
                        safety_ok=proof['controller'].get('safety_ok') if proof else None)
            save_once(root/'result.json',result)
    return result


def run(study_path,trial,policy):
    spec,identity=study(study_path)
    require(policy in spec.ORDER,'unexpected policy')
    require(trial.parent==VOLUME and trial.resolve()==trial and re.fullmatch('tunnel120_[A-Za-z0-9]+',trial.name),
            'new approved NVMe trial directory required')
    require(shutil.disk_usage(VOLUME).free>=12*GIB,'study requires 12 GiB free')
    arm=trial/policy
    index=spec.ORDER.index(policy)
    for earlier in spec.ORDER[:index]:
        prev=trial/earlier
        require(read(prev/'build.json')==dict(identity,policy=earlier)
                and read(prev/'released.json')['GPU_use_released'] and read(prev/'result.json')['terminal_verified']
                and read(prev/'sweep.json')['ok'] and read(prev/'result.json')['safety_ok'] is True,
                'review previous arm before continuing')
    require(index or not trial.exists(),'new run root required')
    require(not arm.exists() and not arm.is_symlink(),'run already exists')
    import rclpy
    rclpy.init(args=[])
    node=rclpy.create_node('scout_study_recorder')
    try:
        wait=time.monotonic()+2.
        while time.monotonic()<wait:
            rclpy.spin_once(node,timeout_sec=.1)
            require(not any(node.count_publishers(k) for k in (*TOPICS,'/scout/points','/clock')),
                    'simulator domain already occupied')
        arm.mkdir(parents=True)
        env=dict(os.environ,SCOUT_SIM_TRACE_RECEIPTS='1',SCOUT_SIM_OBSERVATION_LIMIT=str(spec.OBSERVATIONS),
            SCOUT_SIM_EVIDENCE=str(arm/'feedback'),SCOUT_STUDY_JOURNAL=str(arm/'planning_order.jsonl'),
            SCOUT_CACHE_DIR=str(arm/'cache'),ROS_HOME=str(arm/'ros'),ROS_LOG_DIR=str(arm/'ros/log'),
            PYTHONDONTWRITEBYTECODE='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
        cmd=spec.command(policy,arm)
        save_once(arm/'cmd.json',cmd)
        save_once(arm/'build.json',dict(identity,policy=policy))
        result=collect(arm,cmd,env,spec.OBSERVATIONS,policy,node,rclpy)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    save_once(arm/'released.json',release(arm))
    feedback=arm/'feedback'
    with (arm/'sweep.json').open('xb') as out:
        sweep=subprocess.run([sys.executable,'-B',str(BUILD/'src/scout_sim/scripts/check_sweep.py'),
                  str(feedback/'gazebo_mesh.f64'),str(feedback/'trajectory.jsonl')],stdout=out,env=env)
    report=read(arm/'sweep.json')
    good=result['terminal_verified'] and result['rc']==0 and result['safety_ok'] is True and sweep.returncode==0
    good=good and report['ok'] and report['mesh_sha256']==spec.MESH and report['poses']==spec.OBSERVATIONS
    print(json.dumps(dict(result=result,release=read(arm/'released.json'),sweep_and_evidence_ok=good)),flush=True)
    return int(not good)


if __name__=='__main__':
    parser=ArgumentParser()
    parser.add_argument('mode',choices=['verify-install','run'])
    parser.add_argument('study',type=Path)
    parser.add_argument('--trial',type=Path)
    parser.add_argument('--policy')
    opt=parser.parse_args()
    if opt.mode=='verify-install':
        print(json.dumps(study(opt.study.resolve())[1],indent=2))
    else:
        require(opt.trial is not None and opt.policy,'select study trial and policy')
        with LOCK.open('a') as lock:
            fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
            sys.exit(run(opt.study.resolve(),opt.trial,opt.policy))
