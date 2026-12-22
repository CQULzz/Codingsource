"""Fresh navigation run. Supply one terminal pose. No offline geometry is loaded before shutdown."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
import os
import fcntl
import json
import math
import signal
import subprocess
import time
import tarfile
import sys
from preflight import inspect_args
from archive import DEFAULT, candidates, mirror, record_paths
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'door_followup'))
from release import confirm
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'door_launch'))
from history import ledger
from async_history import AsyncHistory, TraceTail

import rclpy
from rclpy.qos import DurabilityPolicy,QoSProfile
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String
from wire import Wire,STATUS,PATH

here=Path(__file__).resolve().parent
root=here.parents[2]/'build/clean_f1d110d/source'
dev=Path('/tmp/scout77dev')
goal=(1.16,16.36,math.pi/2)
TICK=100_000_000
if os.environ.get('ROS_DOMAIN_ID')!='77' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.getenv('ROS_DISCOVERY_SERVER'):
    raise RuntimeError('Requires isolated ROS 2 on loopback, domain 77')
args=ArgumentParser()
args.add_argument('--label',required=True)
args.add_argument('--output-root',type=Path,default=DEFAULT)
cfg=args.parse_args()
dst,run,small=candidates(cfg.output_root,cfg.label)
cmd=['ros2','launch','scout_bringup','navigation.launch.py','scene:=indoor','rviz:=false',
     'search_profile:=baseline','variance_profile:=cmu','terrain_profile:=flat',
     'goal:='+','.join(str(x) for x in goal),'record:='+str(dst/'audit.jsonl')]
check,show=inspect_args()
if not check['available']:
    raise RuntimeError(check)
reference=json.loads((here.parent/'indoor_door_probe01/cmd.json').read_text())
assert cmd[:-1]==reference[:-2] and reference[-2]=='prefix_profile:=probe'
cmd.insert(-1,'prefix_profile:=sensor')
print(cmd,flush=True)
if any(p.exists() or p.is_symlink() for p in (dst,run,small)):
    raise FileExistsError('Use a fresh trial directory')
(dev/'study39').mkdir(parents=True,exist_ok=True)

lock=(dev/'study39/sim77.lock').open('a')
fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
rclpy.init(args=[])
m=rclpy.create_node('scout_sim_door_log')
until=time.monotonic()+2.
while time.monotonic()<until:
    rclpy.spin_once(m,timeout_sec=.1)
    if any(m.count_publishers(t) for t in ('/clock','/scout/path','/scout/ht','/scout/odom','/scout/navigation_status')):
        raise RuntimeError('Domain 77 is occupied')
dst.parent.mkdir(exist_ok=True)
run.mkdir()
os.environ["ROS_LOG_DIR"]=str(run/"logs")
(run/"logs").mkdir()
dst.mkdir()
small.mkdir()
record_paths(dst,run,small)
(dst/'installed.json').write_text(json.dumps(check,indent=2)+'\n')
(dst/'launch_args.txt').write_text(show)
os.environ['SCOUT_SIM_EVIDENCE']=str(run/'feedback')
os.environ['SCOUT_SIM_TRACE_RECEIPTS']='1'
trace=run/'feedback/trajectory.jsonl'
(dst/'cmd.json').write_text(json.dumps(cmd))
source_manifest={str(p.relative_to(root)):sha256(p.read_bytes()).hexdigest() for p in sorted((root/'src').glob('scout_*/**/*'))
                 if p.is_file() and p.suffix in ('.py','.cpp','.json','.xml') and 'test' not in p.parts}
(dst/'sources.json').write_text(json.dumps(source_manifest,indent=2)+'\n')
mirror(dst)
with tarfile.open(dst/'navigation_src.tar.gz','x:gz') as tar:
    for name,checksum in source_manifest.items():
        if name.startswith(('src/scout_navigation/scout_navigation/','src/scout_bringup/scout_bringup/','src/scout_sim/scripts/')):
            assert sha256((root/name).read_bytes()).hexdigest()==checksum
            tar.add(root/name,arcname=name,recursive=False)
rec=AsyncHistory(dst)
wire=Wire()
def capture(topic,raw):
    wire.pair(topic,raw)
    rec.receive(topic,raw)
tail=TraceTail(trace)
nav=tail.reports
first_failure=None
qos=QoSProfile(depth=24,durability=DurabilityPolicy.TRANSIENT_LOCAL)
def status(r):
    global first_failure
    if not r.get('ok') and first_failure is None:
        first_failure=r
        (dst/'first_rejection.json').write_text(json.dumps(r,indent=2)+'\n')
    if r.get('status')!='revalidated' or len(nav)%50==0:
        print(*(r.get(k) for k in ('version','status','measured_pose','intermediate_target','remaining_goal_m','why')),flush=True)
m.create_subscription(GridMap,'/scout/ht',lambda raw:capture('/scout/ht',raw),qos,raw=True)
m.create_subscription(Odometry,'/scout/odom',lambda raw:capture('/scout/odom',raw),qos,raw=True)
m.create_subscription(String,STATUS,lambda raw:wire.receive(STATUS,raw),qos,raw=True)
m.create_subscription(RosPath,PATH,lambda raw:wire.receive(PATH,raw),qos,raw=True)
reason='launch exited'
start=time.monotonic()
with (dst/'launch.log').open('xb') as log:
    launch=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        while launch.poll() is None:
            rclpy.spin_once(m,timeout_sec=.08)
            if rec.limit(run):
                reason=rec.stop
                break
            previous=len(nav)
            tail.poll()
            if len(tail.rows)>3 and not nav:
                reason='executor receipt trace unavailable'
                break
            for r in nav[previous:]:
                status(r)
            if not nav or len(tail.rows)<2:
                continue
            lines=tail.rows
            q=lines[-1]
            r=nav[-1]
            if r.get('prefix_profile')!='sensor' or r.get('scanner_profile')!='aede_planar_helios' or r.get('search_profile')!='baseline' or r.get('update_profile','full')!='full' or 'update_checks' in r:
                reason='unexpected prefix or search profile'
                break
            if r.get('final_goal') and math.dist(goal,r['final_goal'])>1.e-7:
                reason='changed mission goal'
                break
            stopped=all(line['state']=='reached' and not any(line[k] for k in ('signed_m','turn_rad')) for line in lines[-2:])
            if stopped and r.get('ok') and r.get('at_final_goal') and q['stamp_ns']>r['stamp_ns'] and math.dist(goal[:2],(q['x'],q['y']))<1.e-6 and abs(math.remainder(goal[2]-q['yaw'],math.tau))<1.e-6:
                reason='confirmed terminal pose'
                break
            if len(nav)>=8 and all(not x.get('ok') for x in nav[-8:]) and q['stamp_ns']>r['stamp_ns']:
                reason='eight consecutive rejected decisions'
                break
            if (len(nav)>=20 and all(x.get('remaining_goal_m',1.)>1.e-6 for x in nav[-20:])
                    and len(lines)>12 and all(not any(line[k] for k in ('signed_m','turn_rad')) for line in lines[-12:])):
                reason='stationary for twelve complete steps'
                break
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=30)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid,signal.SIGTERM)
                launch.wait(timeout=12)
        if rclpy.ok():
            deadline=time.monotonic()+.4
            while time.monotonic()<deadline:
                rclpy.spin_once(m,timeout_sec=.025)
        m.destroy_node()
        rclpy.try_shutdown()
        try:
            release=confirm(dst)
            (dst/'released.json').write_text(json.dumps(release,indent=2)+'\n')
            mirror(dst)
            print('Verified all five process exits',release['confirmed_pids'],flush=True)
        except ValueError as error:
            (dst/'release_check_error.txt').write_text(str(error)+'\n')
            print(error,flush=True)
        if trace.exists():
            (dst/'trajectory.jsonl').write_bytes(trace.read_bytes())
        tail.poll()
        stats=rec.close()
        try:
            wire.save(dst)
        except Exception as e:
            (dst/'wire_error.txt').write_text(str(e)+'\n')
        stats['receipt_source']='same-stamp navigation_status captured at the executor before each step'
        stats['receipt_count']=len(nav)
        with (dst/'receipts.jsonl').open('x') as out:
            for item in nav:
                out.write(json.dumps(dict(topic='navigation_status',result=item),separators=(',',':'))+'\n')
        if trace.exists() and (dst/'audit.jsonl').exists():
            stats.update(ledger(dst))
        (dst/'history.json').write_text(json.dumps(stats,indent=2)+'\n')
        result=dict(reason=reason,rc=launch.returncode,elapsed=time.monotonic()-start,
                    first_rejected_ns=first_failure['stamp_ns'] if first_failure else None,
                    actual_navigation_reports=len(nav),goal_xyyaw=goal)
        (dst/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        mirror(dst)
        print(result,flush=True)
if not trace.exists():
    raise SystemExit('No entity trace')
with (dst/'sweep.json').open('xb') as out:
    sweep=subprocess.run(['/usr/bin/python3','-B',str(root/'src/scout_sim/scripts/check_sweep.py'),
                          str(run/'feedback/gazebo_mesh.f64'),str(trace)],stdout=out)
validator=here.parent/'door_preflight/check_passage.py'
if validator.is_file():
    with (dst/'passage.json').open('xb') as out:
        subprocess.run(['/usr/bin/python3','-B',str(validator),str(dst)],stdout=out,check=True)
mirror(dst)
raise SystemExit(int(reason!='confirmed terminal pose' or launch.returncode!=0 or sweep.returncode!=0))
