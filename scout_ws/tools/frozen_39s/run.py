"""Only start the isolated, frozen Scout exploration stack. No rosbag recording."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix

study = Path(__file__).resolve().parent
root = Path(os.environ['SCOUT_FROZEN_PREFIX']).resolve()
if os.environ.get('ROS_DOMAIN_ID') != '77' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('Only local sim domain 77 is allowed')
if os.environ.get('ROS_DISCOVERY_SERVER'):
    raise RuntimeError('No remote discovery')
args = argparse.ArgumentParser()
args.add_argument('policy',choices=['pair','rate'])
args.add_argument('--suffix',default='39')
opts = args.parse_args()
if not opts.suffix.isalnum():
    raise ValueError('Use a fresh alphanumeric run suffix')
lock = (root/'sim77.lock').open('a')
fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
for name in ('scout_bringup','scout_perception','scout_navigation','scout_exploration','scout_sim'):
    if Path(get_package_prefix(name)).resolve() != root/'install'/name:
        raise RuntimeError('Mixed installation for '+name)
manifest = {str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted((root/'install').rglob('*')) if p.is_file() and '__pycache__' not in p.parts}
if not manifest:
    raise RuntimeError('No isolated installation')
install_sha = hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()
src_sha = hashlib.sha256((study/'sources.sha256').read_bytes()).hexdigest()
label = 'indoor_explorelongrviz'+opts.policy+opts.suffix
dst = study.parent/label
work = root/label
work.mkdir()
dst.mkdir()
os.environ['SCOUT_SIM_EVIDENCE'] = str(work/'feedback')
cmd = ['ros2','launch','scout_bringup','exploration.launch.py','scene:=indoor','rviz:=true',
       'variance_profile:=cmu','policy:='+opts.policy,'record:='+str(dst/'audit.jsonl')]
(dst/'cmd.json').write_text(json.dumps(cmd))
(dst/'build.json').write_text(json.dumps(dict(install_sha256=install_sha,sources_manifest_sha256=src_sha,
        frame_budget=390,sim_tick_ns=100000000,policy=opts.policy,domain=77),indent=2)+'\n')
print(label,install_sha,cmd,flush=True)
start = time.monotonic()
trace = work/'feedback/trajectory.jsonl'
reason = 'launch exited'
with (dst/'launch.log').open('xb') as log:
    launch = subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        last = 0
        while launch.poll() is None:
            time.sleep(.08)
            if not trace.exists():
                continue
            readbacks = trace.read_bytes().split(b'\n')[:-1]
            if len(readbacks) >= last + 20:
                last = len(readbacks)
                q = json.loads(readbacks[-1])
                print(label,last,q['odom_xyyaw'],q['state'],flush=True)
            if readbacks and json.loads(readbacks[-1])['stamp_ns']>=39_000_000_000:
                reason = '39 s entity budget reached'
                break
    except KeyboardInterrupt:
        reason = 'manual interruption'
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid,signal.SIGTERM)
                launch.wait(timeout=12)
        result = dict(reason=reason,rc=launch.returncode,elapsed=time.monotonic()-start)
        (dst/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(label,result,flush=True)
if not trace.exists():
    raise RuntimeError('No simulation readback')
(dst/'trajectory.jsonl').write_bytes(trace.read_bytes())
with (dst/'sweep.json').open('xb') as out:
    sweep = subprocess.run(['/usr/bin/python3','-B',str(root/'src/scout_sim/scripts/check_sweep.py'),
                            str(work/'feedback/gazebo_mesh.f64'),str(trace)],stdout=out)
print('sweep',sweep.returncode,flush=True)
raise SystemExit(int(reason!='39 s entity budget reached' or launch.returncode!=0 or sweep.returncode!=0))
