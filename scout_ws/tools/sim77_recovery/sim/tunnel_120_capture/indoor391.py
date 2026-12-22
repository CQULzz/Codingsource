"""Indoor 39 s Scout reference for TARE. Requires the same approved installation."""
from argparse import ArgumentParser
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

from budget import require, save_once
from supervisor import BUILD, VOLUME, LOCK, GIB, collect, release, study, read
from tare_control import COUNT, idle, inspect

POLICY='pair_path_ticks'
MESH='0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
LAUNCH=['ros2','launch','scout_bringup','exploration.launch.py','scene:=indoor','use_sim_time:=true',
        'domain_id:=77','rviz:=false','variance_profile:=cmu','terrain_profile:=flat',
        'search_profile:=baseline','update_profile:=full','sim_step_period:=0.1','sim_nav_timeout:=120.0']


def command(arm):
    return [*LAUNCH,'policy:='+POLICY,'record:='+str((Path(arm)/'audit.jsonl').resolve())]


def run(study_path,manifest_path,source,label):
    _,common=study(study_path)
    frozen=read(manifest_path)
    require(frozen['checked']==common,'Scout/TARE parent build mismatch')
    manifest=frozen['tare']
    require(manifest['scene']=='indoor' and inspect(source,'indoor')==manifest and
            manifest['mesh_sha256']==MESH,'Indoor baseline asset mismatch')
    require(not any(os.getenv(k) for k in ('ROS_STATIC_PEERS','CYCLONEDDS_URI','ROS_DISCOVERY_SERVER')),
            'unexpected network configuration')
    require(re.fullmatch('scout39_[A-Za-z0-9]+',label) and VOLUME.resolve()==VOLUME and
            shutil.disk_usage(VOLUME).free>=12*GIB,'require fresh Scout label and NVMe reserve')
    arm=VOLUME/label
    require(not arm.exists() and not arm.is_symlink(),'Scout trial already exists')
    import rclpy
    rclpy.init(args=[])
    node=rclpy.create_node('scout_study_recorder')
    try:
        idle(node,rclpy)
        arm.mkdir()
        cmd=command(arm)
        save_once(arm/'cmd.json',cmd)
        save_once(arm/'build.json',dict(common,policy=POLICY,frame_budget=COUNT,
                    parent_frame_budget=common['frame_budget'],adapter_manifest=manifest))
        env=dict(os.environ,SCOUT_SIM_TRACE_RECEIPTS='1',SCOUT_SIM_OBSERVATION_LIMIT=str(COUNT),
                 SCOUT_SIM_EVIDENCE=str(arm/'feedback'),SCOUT_STUDY_JOURNAL=str(arm/'planning_order.jsonl'),
                 SCOUT_CACHE_DIR=str(arm/'cache'),ROS_HOME=str(arm/'ros'),ROS_LOG_DIR=str(arm/'ros/log'),
                 OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
        result=collect(arm,cmd,env,COUNT,POLICY,node,rclpy)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    save_once(arm/'released.json',release(arm))
    feedback=arm/'feedback'
    with (arm/'sweep.json').open('xb') as out:
        step=subprocess.run([sys.executable,'-B',str(BUILD/'src/scout_sim/scripts/check_sweep.py'),
                str(feedback/'gazebo_mesh.f64'),str(feedback/'trajectory.jsonl')],stdout=out,env=env)
    sweep=read(arm/'sweep.json')
    require(inspect(source,'indoor')==manifest,'asset change during Scout reference')
    ok=(result['terminal_verified'] and result['rc']==0 and result['safety_ok'] is True and step.returncode==0
        and sweep['ok'] and sweep['poses']==COUNT and sweep['mesh_sha256']==MESH)
    print(json.dumps(dict(complete=ok,result=result),indent=2))
    return int(not ok)


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['inspect','run'])
    p.add_argument('workspace',type=Path)
    p.add_argument('--study',type=Path)
    p.add_argument('--manifest',type=Path)
    p.add_argument('--label')
    args=p.parse_args()
    ws=args.workspace.resolve()
    if args.mode=='inspect':
        manifest=inspect(ws,'indoor')
        require(manifest['mesh_sha256']==MESH,'different indoor mesh')
        print(json.dumps(dict(scene='indoor',policy=POLICY,observations=COUNT,intervals=COUNT-1,
                         launch=LAUNCH,mesh_sha256=MESH),indent=2))
    else:
        require(args.study and args.manifest and args.label,'explicit approved installation and label required')
        with LOCK.open('a') as lock:
            fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
            sys.exit(run(args.study.resolve(),args.manifest,ws,args.label))
