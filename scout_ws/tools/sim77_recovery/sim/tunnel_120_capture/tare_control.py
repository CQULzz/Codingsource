"""Separate 39 s upstream TARE system trial. 'inspect' is offline and read-only."""
from argparse import ArgumentParser
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace
import fcntl
import json
import os
import re
import shutil
import subprocess
import sys
import time

from supervisor import BUILD, VOLUME, LOCK, GIB, collect, release, study, read
from budget import file_hash, require, save_once
from packet_store import TOPICS

COUNT=391
ADAPTERS=('sim_tare.launch.py','sim_planner.py','sim_stream.py','sim_bridge.py','sim_native.py',
          'sim_live_check.py','waypoint_adapter.py','replay.py')
SCOUT=Path('/mnt/data/lzz/Scout_project/home/lzz')
ORIN=Path('/mnt/data/lzz/Orin/workspace')
TARE=ORIN/'build/sim/tare_r1'
NATIVE=ORIN/'indoor_arm64/install/native'
SCENES={'indoor':'qcap_in_q2','tunnel':'longthrough_tu_a1'}


def inspect(source,scene):
    folder=source/'experiments/tare'
    scenario=SCOUT/'Documents/Codex/2026-12-13/a-b-top1-top6-3/work/night_1215/env'/SCENES[scene]/'scenario'
    assets=[TARE/'build/tare_planner_node',TARE/'src/config'/(scene+'.yaml'),
            SCOUT/'ele_scout_kit_github_20260827/src/ht_traversability_ros2/models/student_best_epoch_weights.pth',
            SCOUT/'TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh'/scene/'meshes'/(scene+'.dae')]
    for pkg,binary in [('terrain_analysis','terrainAnalysis'),('terrain_analysis_ext','terrainAnalysisExt')]:
        assets.extend([NATIVE/'lib'/pkg/binary,NATIVE/'share'/pkg/'launch'/(pkg+'.launch')])
    assets.extend(scenario/k for k in ('rays.bin','scout.world','setup.json','gazebo_mesh.f64'))
    pin={name:file_hash(folder/name) for name in ADAPTERS}
    for name in ADAPTERS:
        require(not (folder/name).is_symlink(),'symlinked adapter')
        compile((folder/name).read_bytes(),name,'exec')
    require('def verify_bridge(' in (folder/'sim_live_check.py').read_text() and
            "name='planner'" in (folder/'sim_tare.launch.py').read_text(),'obsolete TARE study hooks')
    return dict(scene=scene,observations=COUNT,intervals=COUNT-1,controller_domain=77,native_domain=81,
                adapters=pin,assets={str(p):file_hash(p) for p in assets},
                mesh_sha256=file_hash(scenario/'gazebo_mesh.f64'))


def prepare(source,arm,label,manifest):
    """Stage only project code. Original executables, configs and sensors stay read-only."""
    dst=arm/'bridge'
    folder=dst/'experiments/tare'
    folder.mkdir(parents=True)
    (dst/'evidence/tare').mkdir(parents=True)
    for name,h in manifest['adapters'].items():
        data=(source/'experiments/tare'/name).read_bytes()
        with (folder/name).open('xb') as out:
            out.write(data)
        require(file_hash(folder/name)==h,'TARE adapter changed during staging')
    spec=spec_from_file_location('sim_live_check',folder/'sim_live_check.py')
    mod=module_from_spec(spec)
    spec.loader.exec_module(mod)
    return SimpleNamespace(out=dst/'evidence/tare'/label,check=mod,
                           launch=folder/'sim_tare.launch.py',root=dst)


def native_exit(bridge):
    exit=read(bridge.out/'exit.json')
    require(exit['all_reaped'] and set(exit['pids'])==set(exit['codes'])=={'native','terrain','extended'}
            and exit['pids']==read(bridge.out/'inputs.json')['pids']
            and not any(Path('/proc',str(p)).exists() for p in exit['pids'].values()),
            'native process retirement unverified')
    return exit


def idle(node,ros):
    end=time.monotonic()+2.
    while time.monotonic()<end:
        ros.spin_once(node,timeout_sec=.1)
        require(not any(node.count_publishers(k) for k in (*TOPICS,'/scout/points','/clock')),
                'simulator domain already occupied')


def run(study_path,manifest_path,source,label):
    _,common=study(study_path)
    frozen=read(manifest_path)
    require(frozen['checked']==common,'TARE parent build mismatch')
    manifest=frozen['tare']
    scene=manifest['scene']
    require(inspect(source,scene)==manifest,'TARE source or asset changed')
    require(not any(os.getenv(k) for k in ('ROS_STATIC_PEERS','CYCLONEDDS_URI','ROS_DISCOVERY_SERVER')),
            'unexpected network configuration')
    require(re.fullmatch('tare39_[A-Za-z0-9]+',label) and VOLUME.resolve()==VOLUME and
            shutil.disk_usage(VOLUME).free>=12*GIB,'require fresh TARE label and NVMe reserve')
    arm=VOLUME/label
    require(not arm.exists() and not arm.is_symlink(),'TARE trial already exists')
    import rclpy
    rclpy.init(args=[])
    node=rclpy.create_node('scout_study_recorder')
    try:
        idle(node,rclpy)
        arm.mkdir()
        bridge=prepare(source,arm,label,manifest)
        cmd=['ros2','launch',str(bridge.launch),'scene:='+scene,'label:='+label,
             'record:='+str(arm/'audit.jsonl'),'rviz:=false']
        save_once(arm/'cmd.json',cmd)
        save_once(arm/'build.json',dict(common,policy='tare',frame_budget=COUNT,
                   parent_frame_budget=common['frame_budget'],adapter_manifest=manifest))
        env=dict(os.environ,SCOUT_SIM_TRACE_RECEIPTS='1',SCOUT_SIM_OBSERVATION_LIMIT=str(COUNT),
                 SCOUT_SIM_EVIDENCE=str(arm/'feedback'),SCOUT_CACHE_DIR=str(arm/'cache'),
                 ROS_HOME=str(arm/'ros'),ROS_LOG_DIR=str(arm/'ros/log'),OMP_NUM_THREADS='1',
                 OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1')
        result=collect(arm,cmd,env,COUNT,'tare',node,rclpy,bridge=bridge)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    gone=release(arm)
    native=native_exit(bridge)
    save_once(arm/'released.json',dict(gone,native_domain=81,native_exit=native))
    feedback=arm/'feedback'
    with (arm/'sweep.json').open('xb') as out:
        step=subprocess.run([sys.executable,'-B',str(BUILD/'src/scout_sim/scripts/check_sweep.py'),
                str(feedback/'gazebo_mesh.f64'),str(feedback/'trajectory.jsonl')],stdout=out,env=env)
    sweep=read(arm/'sweep.json')
    require(inspect(bridge.root,scene)==manifest,'asset or adapter change during TARE run')
    if result['terminal_verified']:
        save_once(arm/'native_check.json',bridge.check.validate(bridge.out,feedback/'terminal.json'))
    ok=(result['terminal_verified'] and result['rc']==0 and result['safety_ok'] is True and step.returncode==0
        and sweep['ok'] and sweep['poses']==COUNT and sweep['mesh_sha256']==manifest['mesh_sha256'])
    print(json.dumps(dict(complete=ok,result=result,native_exit=native),indent=2))
    return int(not ok or not native['all_clean_shutdown'])


if __name__=='__main__':
    p=ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['inspect','run'])
    p.add_argument('workspace',type=Path)
    p.add_argument('--scene',choices=SCENES,default='indoor')
    p.add_argument('--study',type=Path)
    p.add_argument('--manifest',type=Path)
    p.add_argument('--label')
    args=p.parse_args()
    ws=args.workspace.resolve()
    if args.mode=='inspect':
        print(json.dumps(inspect(ws,args.scene),indent=2))
    else:
        require(args.study and args.manifest and args.label,'explicit approved study, TARE inventory and label required')
        with LOCK.open('a') as lock, (ws/'evidence/tare/.domain81.lock').open('r') as upstream:
            for f in (lock,upstream):
                fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
            sys.exit(run(args.study.resolve(),args.manifest,ws,args.label))
