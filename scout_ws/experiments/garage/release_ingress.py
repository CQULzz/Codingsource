#!/usr/bin/env python3
"""Check one closed ingress trial or seal the exit of both serial trials."""
import argparse
from datetime import datetime, timezone
import fcntl
import json
from pathlib import Path
import shlex

from check_protocol import HERE, WS, check_run, digest, require
from prepare_ingress import read, verify
from study_release import closed, exclusive_json


def receipt(folder, direction, info):
    arm = info['proposed'][direction]
    root = folder.parent / arm['run']
    observed = read(folder / (direction+'_exit.json'))
    check = closed(folder, dict(arm, preflight=direction+'_probe.json'))
    profile = check_run(folder, root)
    capture = folder / (direction+'_capture')
    ready = read(capture / 'ready.json')
    require(ready['pid'] == observed['observer_pid'] and ready['domain'] == 79 and
            ready['localhost_only'] and ready['versions'] == list(range(167, 174)) and
            ready['script_sha256'] == digest(HERE/'capture_ingress.py'), 'unexpected observer')
    require(observed['closed'] and observed['exit'] == 0 and observed['run'] == arm['run']
            and observed['command'] == shlex.split(arm['command'])
            and observed['pids'] == check['pids_started_and_finished_cleanly']
            and observed['finish'] == json.loads((root/'finish.log').read_text().strip().removeprefix('GARAGE_DONE '))
            and type(observed['observer_exit']) is int, 'unexpected process receipt')
    bound = [folder/'preflight.json', root/'run.json', root/'finish.log', root/'process.log', capture/'ready.json']
    require(observed['hashes'] == {str(x.relative_to(WS)):digest(x) for x in bound}, 'input changed')
    require(read(root/'run.json')['code_sha256'] == info['runtime_sha256'], 'deployment changed')
    require(datetime.fromisoformat(observed['started']) < datetime.fromisoformat(observed['ended']),
            'bad process times')
    summary = read(capture/'summary.json') if (capture/'summary.json').exists() else None
    require(observed['observer_summary'] == summary, 'observer receipt changed')
    return dict(**check, profile=profile, started=observed['started'], ended=observed['ended'],
                observer_pid=ready['pid'], observer_exit=observed['observer_exit'],
                observer_window_complete=bool(summary and summary['ok']),
                receipt_sha256=digest(folder / (direction+'_exit.json')))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder', type=Path)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument('--arm', choices=('down','up'))
    mode.add_argument('--release', action='store_true')
    args = cli.parse_args()
    folder = args.folder.resolve()
    require((folder/'preflight.json').exists(), 'missing frozen preflight')
    info = verify(folder, sealed=True)
    if args.arm:
        print(json.dumps(receipt(folder, args.arm, info), indent=2))
        return
    rows = [receipt(folder, d, info) for d in ('down','up')]
    require(datetime.fromisoformat(rows[0]['ended']) < datetime.fromisoformat(rows[1]['started']),
            'trials not serial')
    report = dict(domain=79, ROS_LOCALHOST_ONLY=1, runs=rows,
                  preflight_sha256=digest(folder/'preflight.json'),
                  scope='Exit of the ten main processes and two read-only observers in this study. '
                        'Capture, arrival and motion quality are assessed separately.')
    if args.release:
        with (HERE/'.build/session.lock').open('r') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            report.update(GPU_use_released=True, lock_available=True,
                          observed_utc=datetime.now(timezone.utc).isoformat())
            exclusive_json(folder/'released.json', report)
    elif (folder/'released.json').exists():
        sealed = read(folder/'released.json')
        require(sealed['GPU_use_released'] and sealed['lock_available'] and
                all(sealed[k] == v for k,v in report.items()), 'release differs')
        report = sealed
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
