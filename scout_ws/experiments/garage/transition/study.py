"""Static admission, then separately authorized single-use Garage transition supervision."""
import argparse, fcntl, importlib.util, json, os, re, runpy, secrets, shutil, signal, subprocess, sys, tempfile, time
from pathlib import Path
import xml.etree.ElementTree as ET
from substeps import HERE,G,P,WS,E,sha,need
from deploy import STAGE,ISO,PACKAGES,NAME,RUN,CAP,GOAL,ARGS,REV

PROTOCOL=P/'plan.json'
LOCK=G/'.build/session.lock'
TRIAL=P/'window_01'
DATA=E/'grade_transition_review_01'
def load(p):return json.loads(p.read_bytes())
def save(p,data):
    f=p.with_suffix('.pending')
    with f.open('x') as out:json.dump(data,out,indent=2,allow_nan=False,ensure_ascii=False);out.write('\n')
    os.link(f,p);f.unlink()

def local():
    need(os.getenv('ROS_DOMAIN_ID')=='79' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
         and os.getenv('RMW_IMPLEMENTATION')=='rmw_cyclonedds_cpp' and not any(os.getenv(k) for k in
         ('ROS_DISCOVERY_SERVER','CYCLONEDDS_URI','GARAGE_X','GARAGE_Y','SCOUT_GAZEBO_SESSION',
          'SCOUT_CREST_SESSION','SCOUT_TRANSITION_TRACE','SCOUT_DATA_ROOT','SCOUT_GPU_ENV','SCOUT_ASSETS')),
         'clean local 79 environment required')
    for pkg in PACKAGES:
        need(Path(importlib.util.find_spec(pkg).origin).resolve()==STAGE/pkg/'__init__.py','foreign package '+pkg)
    need(sys.executable=='/usr/bin/python3','require system Python')

def identity():
    x=load(P/'runtime.json')
    need(x['git']==REV and x['plugin_sha256']==sha(ISO) and x['sha256']=={
        str(p.relative_to(STAGE)):sha(p) for p in STAGE.rglob('*') if p.is_file()},'staged sources changed')
    for p in (G/'world.cpp',G/'contact.hpp',G/'bridge.hpp',G/'contact_test.cpp',G/'ros_port.cpp'):
        from instrument import EXPECTED
        need(sha(p)==EXPECTED[p.name],'garage parent changed')
    pinned=[P/'runtime.json',P/'REGISTERED.md',P/'contact_cpu.json',DATA/'REVIEW.sha256',
         DATA/'section.json',DATA/'INPUTS.sha256',P/'cdr/offline_03.json',
         P/'rays/SHA256SUMS',P/'shapes/SHA256SUMS',P/'cdr/SHA256SUMS',
         HERE/'.build/source/observer.patch',HERE/'.build/source/trace.hpp',
         HERE/'.build/source/world.cpp',HERE/'.build/source/contact_test.cpp',HERE/'.build/source/laser.o',
         G/'capture_ingress.py',G/'audit_beams.py',G/'audit_pose.py',G/'qualify.py',
         WS/'src/scout_sim/scripts/check_sweep.py',
         WS/'install/scout_perception/share/scout_perception/launch/perception.launch.py',
         WS/'install/scout_navigation/lib/scout_navigation/planner',
         WS/'install/scout_perception/lib/scout_perception/perception']
    pinned+=sorted(f for f in HERE.iterdir() if f.is_file() and f.suffix in ('.py','.hpp','.sh'))
    from scout_perception.runtime import WEIGHTS
    need(sha(WEIGHTS)=='0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4','weights changed')
    need(load(P/'contact_cpu.json')['byte_identical_summary'] and
         load(DATA/'section.json')['static_mid_crest']['prism_face_intersections']['body']==[45366,45886],
         'missing fixed adverse case')
    model=Path(load(DATA/'section.json')['dae']).parents[1]
    models={k:sha(model/k) for k in ('model.sdf','model.config')}
    need(models=={'model.sdf':'c24b5627df578f2cb731f1b6fe7d9b5c0640b56b5078c6e1473b5a2932a3499e',
                  'model.config':'f7560330d29fa7fbcfa950dcef564ed8392a6d03adbac964b26af525c0223de7'},
         'Garage model selection changed')
    for group in ('rays','shapes','cdr'):
        for line in (P/group/'SHA256SUMS').read_text().splitlines():
            digest,key=line.split('  ',1)
            need(sha(WS/key)==digest,'changed CPU qualification: '+key)
    need(load(P/'cdr/offline_03.json')['ok'],'missing CDR qualification')
    return dict(sha256={str(p.relative_to(WS)):sha(p) for p in pinned},weights_sha256=sha(WEIGHTS),
                model_sha256=models,
                plugin_sha256=sha(ISO),revision=REV)

def prepare():
    # Construct Launch actions only. No launch service, ROS context, device call or simulator.
    import yaml
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    from scout_navigation.engine import Engine, quantize
    from scout_navigation.prior import zone
    from scout_perception.runtime import gpu_env
    local()
    proof=identity()
    module=runpy.run_path(str(STAGE/'garage.launch.py'))
    ctx=LaunchContext()
    for action in module['generate_launch_description']().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(ctx)
    cmd=['ros2','launch',str(STAGE/'garage.launch.py')]+[k+':='+v for k,v in ARGS.items()]+['sim_record_dir:='+str(RUN)]
    context_key='SCOUT_CREST_SESSION'
    token='/scout_sim/run_'+secrets.token_hex(8)
    ctx.environment[context_key]=token
    try:
        with tempfile.TemporaryDirectory() as td:
            dest=Path(td)/'run'
            cfg=ctx.launch_configurations
            cfg.update(**ARGS,sim_record_dir=str(dest))
            # Use the actual factory, without taking the live domain lock for a dry inspection.
            jobs=module['make_jobs'](ctx,dict(ctx.environment))
            need(len(jobs)==5 and jobs[1].node_package=='scout_navigation','unexpected graph')
            planner=jobs[1];planner._perform_substitutions(ctx)
            y,=[perform_substitutions(ctx,s) for s in planner.cmd if any('launch_params_' in str(getattr(v,'text','')) for v in s)]
            params=next(iter(yaml.safe_load(Path(y).read_text()).values()))['ros__parameters']
            need(params==dict(use_sim_time=True,mode='navigation',frame_id='map',sim_prior=True,policy='pair',
                     goal_topic='/goal_pose',prefix_profile='progress',default_goal=GOAL),'planner received extra inputs')
            for job in (jobs[0],jobs[-2],jobs[-1]):job.process_description.prepare(ctx,job)
            observer,server,tracker=[job.process_description for job in (jobs[0],jobs[-2],jobs[-1])]
            env=server.final_env
            need(env==tracker.final_env and env['SCOUT_GAZEBO_SESSION']==token and
                env['SCOUT_TRANSITION_TRACE']==str(dest/'entity_ms.bin') and (dest/'commands').is_dir() and
                env['GAZEBO_MASTER_URI'].startswith('http://127.0.0.1:') and env['GARAGE_MAX_FRAMES']=='320'
                and env['GARAGE_STOP_AT_GOAL']=='1' and env['GARAGE_HOLD']==env['GARAGE_PROBE']==env['GARAGE_SAMPLE_FRAMES']=='0'
                and 'sync_nav:=true' in tracker.final_cmd and str(STAGE/'tracker.py') in tracker.final_cmd,
                'unexpected plugin or controller configuration')
            need(not any(k in ctx.environment or k in observer.final_env for k in
                ('GARAGE_X','GARAGE_Y','SCOUT_GAZEBO_SESSION','SCOUT_TRANSITION_TRACE')),'fixture leaked')
            world=ET.parse(server.final_cmd[-1])
            model,=[m for m in world.findall('.//include') if m.findtext('uri')=='model://garage']
            need([float(x) for x in model.findtext('pose').split()]==[-40.,-41.,0.,0.,0.,0.],'world shift')
            actual=[float(x) for x in world.findtext(".//model[@name='scout_lab']/pose").split()]
            need(actual==[0.,0.,3.012074813035552,0.,0.,-1.5707963267948966],'bad spawn')
            plugin=world.find(".//plugin[@name='scout_rolling_laser']")
            need(plugin.get('filename')==str(ISO) and [float(plugin.findtext(k)) for k in
                ('max_pitch_deg','max_roll_deg','max_support_error_m')]==[25.,20.,.02],'wrong body guard')
            meta=load(dest/'run.json')
            engine=Engine(GOAL,sim_prior=True,mode='navigation',policy='pair',prefix_profile='progress')
            need(engine.search_profile=='baseline' and engine.update_profile=='full' and
                 tuple(quantize(engine.goal))==(0,-175,12) and len(zone((0.,0.),(-75,-75),(151,151)))==17393,
                 'planning defaults changed')
            # Verify discovery inside the actual perception process environment, without importing GPU code.
            child=subprocess.check_output([sys.executable,'-B','-c',
                "import importlib.util;print(importlib.util.find_spec('scout_perception').origin)"],
                env=dict(os.environ,**gpu_env()),text=True).strip()
            need(Path(child).resolve()==STAGE/'scout_perception/__init__.py','perception shadowed')
            need('terrain_profile' in (STAGE/'garage.launch.py').read_text()
                 and "'terrain_profile': 'local_plane'" in (STAGE/'garage.launch.py').read_text(),'terrain mode')
            return dict(registered=ARGS,domain=79,localhost_only=True,run=str(RUN),capture=str(CAP),
                runtime=meta,planner_parameters=params,prior_cells=17393,identity=proof,command=cmd,
                geometry_precheck_pass=False,expected_prism_faces=[45366,45886],
                scope='CPU launch inspection only. No simulator, GPU, DDS context, route, score or movement.')
    finally:ctx.environment.pop(context_key,None)

def free():
    with LOCK.open('r') as f:fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
    active={}
    for p in Path('/proc').glob('[0-9]*/comm'):
        try:
            cmd=p.read_text().strip()
            if cmd in ('gzserver','gzclient','perception','planner','rviz2'):active[p.parent.name]=cmd
        except (FileNotFoundError,ProcessLookupError):pass
    need(not active,'active simulation jobs '+repr(active))
    return True

def idle():
    need(not any(p.exists() for p in (TRIAL,RUN,CAP)),'preserve previous launch or partial attempt')
    need(CAP.parent.is_dir() and CAP.parent.stat().st_dev!=P.stat().st_dev and
         shutil.disk_usage(CAP.parent).free>3_000_000_000 and shutil.disk_usage(P).free>400_000_000,'NVMe or space missing')

def execute(plan):
    local();idle();free()
    need(os.isatty(0) and os.tcgetpgrp(0)==os.getpgrp(),'foreground terminal required')
    TRIAL.mkdir(mode=0o700)
    session='/scout_sim/run_'+secrets.token_hex(8)
    save(TRIAL/'before.json',dict(pid=os.getpid(),session=session,when_ns=time.time_ns(),
         plan_sha256=sha(PROTOCOL),command=plan['command']))
    from capture import names
    children={};received=[];sent=[];failure=None
    def forward(s,frame):
        received.append([time.time_ns(),s])
    def interrupt(name,reason):
        p=children.get(name)
        if p and p.poll() is None and not any(i['name']==name for i in sent):
            p.send_signal(signal.SIGINT)
            sent.append(dict(name=name,pid=p.pid,when_ns=time.time_ns(),reason=reason))
    for s in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(s,forward)
    def start(name,argv,env):
        with (TRIAL/(name+'.log')).open('xb') as f:
            child=subprocess.Popen(argv,cwd=WS,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,
                    env=env,start_new_session=True)
        children[name]=child
        save(TRIAL/(name+'.json'),dict(pid=child.pid,argv=argv,when_ns=time.time_ns()))
        return child
    try:
        obs=start('capture',[sys.executable,'-B',str(HERE/'capture.py'),'record',str(RUN),str(CAP),'--session',session],dict(os.environ))
        until=time.monotonic()+30
        while not received and obs.poll() is None and time.monotonic()<until and not (CAP/'ready.json').is_file():
            time.sleep(.1)
        need(not received and obs.poll() is None and (CAP/'ready.json').is_file(),'capture not ready or interrupted')
        ready=load(CAP/'ready.json')
        need(not received and obs.poll() is None and ready['pid']==obs.pid and ready['domain']==79 and
             ready['localhost_only'] and ready['ready'] and ready['session']==session and
             ready['topics']==list(names(session).values()) and ready['script_sha256']==sha(HERE/'capture.py'),'capture admission')
        main=start('launch',plan['command'],dict(os.environ,SCOUT_CREST_SESSION=session))
        while main.poll() is None:
            if (received or (obs.poll() is not None and not (RUN/'finish.log').is_file())):
                interrupt('launch','external_signal' if received else 'capture_stopped_early');break
            time.sleep(.25)
        main.wait()
    except Exception as exc:
        failure=f'{type(exc).__name__}: {exc}'
        interrupt('launch','driver_exception')
        if 'launch' in children:children['launch'].wait()
    finally:
        obs=children.get('capture')
        if obs:
            if 'launch' not in children:interrupt('capture','no_launch')
            try:obs.wait(timeout=12)
            except subprocess.TimeoutExpired:
                interrupt('capture','after_launch_drain')
                try:obs.wait(timeout=20)
                except subprocess.TimeoutExpired:failure=failure or 'capture termination not verified'
        save(TRIAL/'driver.json',dict(pid=os.getpid(),when_ns=time.time_ns(),signals=received,
             interrupts=sent,failure=failure,children={n:dict(pid=p.pid,exit=p.poll()) for n,p in children.items()}))
    return close()

def launch_state(root,run,driver):
    if (root/'launch.json').is_file():
        need((root/'launch.log').is_file(),'launch log missing')
        return 'started'
    need(driver and set(driver['children'])=={'capture'} and driver['failure']
         and driver['children']['capture']['exit'] is not None and not run.exists()
         and not (root/'launch.log').exists() and not (root/'launch.pending').exists(),
         'cannot prove launch absent')
    return 'not_started'

def close():
    local()
    before=load(TRIAL/'before.json');need(before['plan_sha256']==sha(PROTOCOL),'incorrect launch provenance')
    if (TRIAL/'released.json').exists():return load(TRIAL/'released.json')
    driver=load(TRIAL/'driver.json') if (TRIAL/'driver.json').exists() else None
    need(driver and driver['pid']==before['pid'],'missing or inconsistent supervisor receipt')
    state=launch_state(TRIAL,RUN,driver)
    checked={}
    names=('capture','launch') if state=='started' else ('capture',)
    need(set(names)==set(driver['children']),'child provenance incomplete')
    for name in names:
        pid=load(TRIAL/(name+'.json'))['pid']
        need(driver['children'][name]['pid']==pid,'child provenance mismatch')
        need(not Path('/proc',str(pid)).exists(),'participant still present')
        try:os.killpg(pid,0)
        except ProcessLookupError:pass
        else:raise RuntimeError('child process group still active')
        checked[name]=pid
    log=(TRIAL/'launch.log').read_text(errors='replace') if state=='started' else ''
    processes=re.findall(r'process started with pid \[(\d+)\]',log)
    need(all(not Path('/proc',s).exists() for s in processes),'active participant')
    free()
    result=dict(GPU_use_released=True,domain=79,when_ns=time.time_ns(),lock_available=True,
          exited_groups=checked,exited_launch_pids=processes,driver=driver,launch_state=state,
          plan_sha256=sha(PROTOCOL),before_sha256=sha(TRIAL/'before.json'),
          launch_sha256=sha(TRIAL/'launch.log') if state=='started' else None,
          capture_summary=sha(CAP/'summary.json') if (CAP/'summary.json').exists() else None,
          identified_run=(RUN/'run.json').exists() and load(RUN/'run.json')==load(PROTOCOL)['runtime'],
          finish=(RUN/'finish.log').read_text() if (RUN/'finish.log').exists() else None,
          scope='Process release only. Success, failure and missing evidence are audited offline.')
    save(TRIAL/'released.json',result)
    return result
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('inspect','seal','execute','close'))
    mode=parser.parse_args().action
    if mode=='close':record=close()
    else:
        record=prepare()
        if mode=='seal':
            idle();save(PROTOCOL,record)
        if PROTOCOL.exists():need(load(PROTOCOL)==record,'frozen preflight drift')
        if mode=='execute':
            need(PROTOCOL.exists(),'missing sealed plan')
            record=execute(record)
    print(json.dumps(record,indent=2,allow_nan=False,ensure_ascii=False))
    if mode=='execute' and (record['driver']['failure'] or record['driver']['signals'] or
            not record['identified_run'] or not record['finish'] or
            any(c['exit']!=0 for c in record['driver']['children'].values())):
        sys.exit(2)
