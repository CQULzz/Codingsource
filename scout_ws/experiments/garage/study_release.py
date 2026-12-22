#!/usr/bin/env python3
"""Print/save the frozen four-arm plan or attest that all its processes exited.

This helper cannot launch a trial. A release marker is independent of success
at the navigation goal, and can only be written after the last closed arm.
"""
import argparse
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import re
import shlex

from check_protocol import HERE, WS, check, command, deployed, digest, require, verify_overlay

ORDER = (('down','progress'), ('down','probe'), ('up','progress'), ('up','probe'))


def prepare(folder):
    overlay = folder/'pinned'
    verify_overlay(overlay,False)
    manifest = json.loads((folder/'manifest.json').read_bytes())
    require(manifest==check(folder,overlay),'protocol drift')
    initial = json.loads((folder/'cpu_handoff.json').read_bytes())
    require(initial['manifest_sha256']==digest(folder/'manifest.json') and
            initial['identity_sha256']==digest(overlay/'identity.json'), 'preflight changed')
    rows=[]
    for direction,profile in ORDER:
        label = direction+'_'+profile
        case = json.loads((folder/f'{label}.json').read_bytes())
        name = 'grade10_'+label+'_01'
        args = shlex.split(command(direction,case['arguments']))
        idx = args.index('experiments/garage/run.sh')
        args[idx-1] = 'GARAGE_RUN_NAME='+name
        args[idx:idx+1] = ['/bin/bash',str((overlay/'run.sh').relative_to(WS))]
        require(args[-1]=='prefix_profile:='+profile and args[-2]=='max_frames:=320',
                'wrong arm command')
        rows.append(dict(order=len(rows)+1,run=name,preflight=label+'.json',command=shlex.join(args)))
    return dict(domain=79,localhost_only=True,working_directory=str(WS),arms=rows,
                release_file=str((folder/'released.json').relative_to(WS)),
                protocol_sha256=digest(folder/'manifest.json'),identity_sha256=digest(overlay/'identity.json'),
                cpu_handoff_sha256=digest(folder/'cpu_handoff.json'),
                study_checker_sha256=digest(Path(__file__)),
                scope='Serial plan only. No reservation, execution, release or mission outcome implied.')


def participants(log):
    start = re.findall(r'^\[INFO\] \[([^]]+)\]: process started with pid \[(\d+)\]',log,re.M)
    stop = re.findall(r'^\[INFO\] \[([^]]+)\]: process has finished cleanly \[pid (\d+)\]',log,re.M)
    require(len(start)==len(stop)==5 and sorted(start)==sorted(stop) and
            {name for name,_ in start}=={'planner-2','perception-3','python3-1','gzserver-4','python3-5'}
            and len({pid for _,pid in start})==5, 'missing or unclean process exit')
    return dict(start)


def closed(folder, arm):
    root = folder.parent/arm['run']
    case = json.loads((folder/arm['preflight']).read_bytes())
    actual = json.loads((root/'run.json').read_bytes())
    expected = {str(deployed(k,folder/'pinned').relative_to(WS)):h for k,h in case['source_sha256'].items()}
    require(actual['code_sha256']==expected and actual['assets_sha256']==case['assets_sha256'] and
            actual['arguments']==case['arguments'] and actual['domain_id']==79 and actual['localhost_only']
            and actual['mode']=='navigation','unexpected arm identity')
    path = root/'process.log'
    if not path.exists():
        path = HERE/'.build'/(root.name+'.log')
    log = path.read_text()
    exit_pids = participants(log)
    finish_text = (root/'finish.log').read_text().strip()
    require(finish_text.startswith('GARAGE_DONE ') and log.count(finish_text)==1,'unmatched completion')
    finish = json.loads(finish_text.removeprefix('GARAGE_DONE '))
    require(not finish['hold'] and 0<finish['frames']<=case['max_frames'] and
            finish['frames']*100000000==finish['stamp_ns']==finish['nav_ack_ns'],'missing final feedback')
    return dict(run=root.name,reason=finish['reason'],frames=finish['frames'],
                at_final_goal=finish['at_final_goal'],pids_started_and_finished_cleanly=exit_pids,
                process_log_sha256=digest(path),run_sha256=digest(root/'run.json'),
                finish_sha256=digest(root/'finish.log'))


def exclusive_json(path, data):
    # Hard link makes the complete JSON visible to readers in one operation.
    tmp = path.with_suffix('.pending')
    with tmp.open('x') as out:
        json.dump(data,out,indent=2,allow_nan=False)
        out.write('\n')
    path.hardlink_to(tmp)
    tmp.unlink()


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('protocol',type=Path)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument('--prepare',action='store_true')
    mode.add_argument('--release',action='store_true')
    args = cli.parse_args()
    folder = args.protocol.resolve()
    plan = prepare(folder)
    path = folder/'four_arm_plan.json'
    if args.prepare:
        for arm in plan['arms']:
            require(not (folder.parent/arm['run']).exists() and
                    not (HERE/'.build'/(arm['run']+'.log')).exists(), 'run already exists')
        exclusive_json(path,plan)
    if args.release:
        require(plan==json.loads(path.read_bytes()),'plan changed')
        with (HERE/'.build/session.lock').open('r') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            closed_runs = [closed(folder,arm) for arm in plan['arms']]
            report = dict(GPU_use_released=True,domain=79,ROS_LOCALHOST_ONLY=1,lock_available=True,
                          observed_utc=datetime.now(timezone.utc).isoformat(),runs=closed_runs,
                          plan_sha256=digest(path),scope='All 20 Garage child processes closed. '
                          'This is not a claim about other domains, scientific validity or goal attainment.')
            exclusive_json(folder/'released.json',report)
        print(json.dumps(report,indent=2))
    else:
        print(json.dumps(plan,indent=2))


if __name__=='__main__':
    main()
