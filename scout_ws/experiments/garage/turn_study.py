#!/usr/bin/env python3
"""Pin, check or explicitly execute the isolated single-goal Garage turn trial.

Only --execute runs participants. Use it once during a coordinated GPU slot.
An observer failure never fabricates a missing frame or restarts the trial.
"""
import argparse
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import shlex
import shutil
import signal
import subprocess
import sys
import time

from capture_ingress import local_only
from check_protocol import EVIDENCE, HERE, WS, digest, require
from prepare_ingress import read, verify
from study_release import exclusive_json, participants

BASE = EVIDENCE/'ingress_protocol_01'
P = EVIDENCE/'turn_protocol_01'
NVME = Path('/mnt/data/scout_research_20261219')
NAME = 'turn32x24_01'
RUN = EVIDENCE/NAME
CAP = NVME/'garage'/NAME
LOG = HERE/'.build'/(NAME+'.log')


def preflight():
    local_only()
    info = verify(BASE,imports=True,sealed=True)
    case = read(P/'launch.json')
    geometry = read(P/'geometry.json')
    old = info['proposed']['down']
    expected = shlex.split(old['command'])
    expected[expected.index('goal:='+old['arguments']['goal'])]='goal:=3.2,2.4,0'
    expected[expected.index('GARAGE_RUN_NAME='+old['run'])]='GARAGE_RUN_NAME='+NAME
    require(case['ok'] and case['run']==NAME and shlex.split(case['command'])==expected
            and case['runtime_sha256']==info['runtime_sha256'] and case['assets_sha256']==info['assets_sha256']
            and case['arguments']==dict(old['arguments'],goal='3.2,2.4,0')
            and case['planner_parameters']==dict(old['planner_parameters'],default_goal='3.2,2.4,0')
            and case['geometry_sha256']==digest(P/'geometry.json')
            and case['checker_sha256']==digest(HERE/'check_turn_launch.py')
            and case['source_preflight_sha256']==digest(BASE/'preflight.json'),'prepared command drift')
    require(geometry['checker_sha256']==digest(HERE/'qualify_turn.py') and geometry['primary']['ok']
            and not geometry['negative_control']['ok'] and read(BASE/'released.json')['GPU_use_released'],
            'unqualified target or unclosed prior study')
    negative=read(P/'straight_negative.json')
    require(not negative['passed'] and not negative['criteria']['continuous_same_sign_roll']
            and negative['auditor_sha256']==digest(HERE/'audit_turn.py'), 'straight control mismatch')
    checks = ['geometry.json','launch.json','straight_negative.json','surface_checks.json',
              'missing_extent.json','wrong_direction.json']
    require(not read(P/'missing_extent.json')['ok'] and not read(P/'wrong_direction.json')['ok']
            and all(s['passed_native_geometry'] and not s['first_down_then_cross'] and
                    s['checker_sha256']==digest(HERE/'audit_turn_surface.py')
                    for s in read(P/'surface_checks.json')), 'negative or geometry check drift')
    for d in ('down','up'):
        checks += [d+'_verify.json', d+'_scores.json']
        window = read(P/(d+'_verify.json'))
        score = read(P/(d+'_scores.json'))
        require(window['ok'] and window['samples']==42 and not window['full_run']
                and score['ok'] and not score['full_run'] and len(score['frames'])==7,
                'real recorded-window control not confirmed')
    files = ('turn_study.py','capture_turn.py','capture_ingress.py','check_turn_launch.py',
             'qualify_turn.py','audit_turn.py','audit_turn_surface.py','audit_turn_scores.py',
             'audit_pose.py','audit_beams.py','audit_navigation.py','audit_direction.py','verify.sh',
             'qualify.py','qualify_directions.py','study_release.py','check_protocol.py','prepare_ingress.py')
    return dict(run=NAME,command=expected,domain=79,localhost_only=True,capture=str(CAP),
                launch_dir=str(WS),runtime_files=len(info['runtime_sha256']),
                control_sha256={name:digest(P/name) for name in checks},
                auxiliary_sha256={name:digest(HERE/name) for name in files},
                motion_evaluation_thresholds=negative['thresholds'],
                scope='Preflight only. The simulation receives a single goal and the same private '
                      'runtime as grade10_down_ingress_01. Five read-only subscriptions archive '
                      'all frames. Static qualification and offline tests are not planner inputs.')


def lock_free():
    with (HERE/'.build/session.lock').open('r') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)


def fresh():
    lock_free()
    for path in (RUN,CAP,LOG,P/'observer.log',P/'console.log',P/'released.json'):
        require(not path.exists(), 'existing data, do not repeat: '+str(path))
    require(NVME.is_dir() and NVME.stat().st_dev!=EVIDENCE.stat().st_dev
            and shutil.disk_usage(NVME).free>2_000_000_000
            and shutil.disk_usage(P).free>300_000_000,'missing NVMe root or insufficient space')


def utc():
    return datetime.now(timezone.utc).isoformat()


def execute(plan):
    fresh()
    for path in Path('/proc').glob('[0-9]*/comm'):
        try:
            name=path.read_text().strip()
        except FileNotFoundError:
            continue
        require(name not in ('gzserver','planner','perception','rviz2'), 'active participant: '+name)
    with (P/'observer.log').open('x') as log, (P/'console.log').open('x') as console:
        obs = subprocess.Popen([sys.executable,'-B',str(HERE/'capture_turn.py'),'record',str(RUN),str(CAP)],
                               stdout=log,stderr=subprocess.STDOUT)
        try:
            until=time.monotonic()+25
            while obs.poll() is None and time.monotonic()<until and not (CAP/'ready.json').exists():
                time.sleep(.1)
            require(obs.poll() is None and (CAP/'ready.json').is_file(), 'observer did not start')
            ready=read(CAP/'ready.json')
            require(ready['pid']==obs.pid and ready['script_sha256']==plan['auxiliary_sha256']['capture_turn.py']
                    and ready['domain']==79 and ready['localhost_only'],'observer drift')
            start=utc()
            print('Starting',start,plan['command'],'observer',obs.pid,flush=True)
            main=subprocess.run(plan['command'],cwd=WS,stdout=console,stderr=subprocess.STDOUT)
        finally:
            try:
                obs.wait(timeout=10)
            except subprocess.TimeoutExpired:
                obs.send_signal(signal.SIGINT)
                obs.wait(timeout=15)
    lock_free()
    require(main.returncode==0,'launch failed, preserve logs')
    with (RUN/'process.log').open('xb') as stream:
        stream.write(LOG.read_bytes())
    console=LOG.read_text()
    closed=participants(console)
    last=(RUN/'finish.log').read_text().strip()
    require(last.startswith('GARAGE_DONE ') and console.count(last)==1,'missing terminal feedback')
    finish=json.loads(last.removeprefix('GARAGE_DONE '))
    require(not finish['hold'] and 0<finish['frames']<=320 and
            finish['stamp_ns']==finish['nav_ack_ns']==finish['frames']*100000000,'bad final acknowledgement')
    case,run=read(P/'launch.json'),read(RUN/'run.json')
    require(run['domain_id']==79 and run['localhost_only'] and run['mode']=='navigation'
            and run['arguments']==case['arguments'] and run['assets_sha256']==case['assets_sha256']
            and run['code_sha256']==case['runtime_sha256'],'launch identity changed')
    report=dict(GPU_use_released=True,domain=79,localhost_only=True,lock_available=True,
                started_utc=start,closed_utc=utc(),closed=closed,observer_pid=obs.pid,
                observer_exit=obs.returncode,run=NAME,main_exit=main.returncode,finish=finish,
                capture=str(CAP),capture_summary=read(CAP/'summary.json') if (CAP/'summary.json').exists() else None,
                plan_sha256=digest(P/'manifest.json'),
                files_sha256={k:digest(RUN/k) for k in ('process.log','finish.log','run.json',
                                                         'navigation.jsonl','trajectory.jsonl')},
                scope='Process exit receipt only. Passage and raw observation completeness require offline checks.')
    exclusive_json(P/'released.json',report)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--prepare',action='store_true')
    mode.add_argument('--execute',action='store_true')
    args=parser.parse_args()
    plan=preflight()
    if args.prepare:
        fresh()
        exclusive_json(P/'manifest.json',plan)
    require(read(P/'manifest.json')==plan,'manifest has changed')
    print(json.dumps(execute(plan) if args.execute else plan,indent=2,allow_nan=False))
