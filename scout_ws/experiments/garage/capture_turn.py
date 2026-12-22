#!/usr/bin/env python3
"""One strictly passive all-frame Garage CDR archive, with offline verification.

Capture starts before the private launch. The only file polled during capture
is the final receipt, to allow draining the last callbacks before closing.
"""
import argparse
from collections import Counter, defaultdict
import gzip
import json
import os
from pathlib import Path
import signal
import time

from capture_ingress import (STEP, TOPICS, NAV, EXEC, check_path, digest, filename, interfaces,
                             local_only, pose_values, require, stamp_of, write_new)


def record(run, folder):
    local_only()
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from rclpy.signals import SignalHandlerOptions
    types = interfaces()
    require(not run.exists() and not folder.exists(), 'new run and capture directories required')
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    counts, last = Counter(), {}
    boundary = stop = error = node = None
    received = 0

    def interrupt(number, _):
        nonlocal stop
        stop = signal.Signals(number).name

    def callback(topic):
        def receive(raw):
            nonlocal received
            at = time.time_ns()
            stamp = stamp_of(topic, deserialize_message(raw, types[topic]))
            v = stamp//STEP
            if v == 0:
                return
            require(1 <= v <= 320 and v >= last.get(topic,0), 'clock reset or outside trial')
            last[topic] = v
            counts[v,topic] += 1
            n = counts[v,topic]
            name = filename(v,topic,n)
            blob = gzip.compress(raw,compresslevel=1,mtime=0)
            with (folder/name).open('xb') as out:
                out.write(blob)
            row = dict(version=v,stamp_ns=stamp,topic=topic,index=n,file=name,received_ns=at,
                       cdr_bytes=len(raw),cdr_sha256=digest(raw),gzip_sha256=digest(blob))
            ledger.write(json.dumps(row,separators=(',',':'))+'\n')
            received = time.monotonic()
        return receive

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig,interrupt)
    try:
        with (folder/'records.jsonl').open('x',buffering=1) as ledger:
            rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
            node = Node('garage_turn_capture', use_global_arguments=False, enable_rosout=False,
                        start_parameter_services=False)
            for topic,kind in types.items():
                profile = QoSProfile(depth=8,reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.VOLATILE if topic=='odom' else DurabilityPolicy.TRANSIENT_LOCAL)
                node.create_subscription(kind,'/scout/'+topic,callback(topic),profile,raw=True)
            write_new(folder/'ready.json',dict(pid=os.getpid(),domain=79,localhost_only=True,
                      script_sha256=digest(Path(__file__).read_bytes()),topics=list(TOPICS),time_ns=time.time_ns()))
            while not stop and rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.12)
                if (run/'finish.log').is_file():
                    if boundary is None:
                        boundary = time.monotonic()
                    if time.monotonic() - max(received,boundary) > 1.5:
                        stop = 'run_finished'
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    total = 0
    if stop == 'run_finished':
        total = json.loads((run/'finish.log').read_text().strip().removeprefix('GARAGE_DONE '))['frames']
    gaps = [(v,t,counts[v,t]) for v in range(1,total+1) for t in TOPICS
            if not counts[v,t] or (t!=EXEC and counts[v,t]!=1)]
    ok = bool(not error and 0<total<=320 and not gaps and all(last.get(t)==total for t in TOPICS))
    report = dict(ok=ok,stop=stop,error=error,frames=total,last=last,gaps=gaps,
                  samples=sum(counts.values()),records_sha256=digest((folder/'records.jsonl').read_bytes()))
    write_new(folder/'summary.json',report)
    return report


def verify(run,folder,window=False):
    from rclpy.serialization import deserialize_message, serialize_message
    types = interfaces()
    log = (folder/'records.jsonl').read_bytes()
    summary = json.loads((folder/'summary.json').read_bytes())
    rows = [json.loads(line) for line in log.splitlines()]
    require(summary['ok'] and len(rows)==summary['samples']
            and digest(log)==summary['records_sha256'], 'incomplete or changed journal')
    nav = (run/'navigation.jsonl').read_bytes()
    trail = (run/'trajectory.jsonl').read_bytes()
    trace = [json.loads(s) for s in trail.splitlines()]
    frames = range(167,174) if window else range(1,len(trace)+1)
    if not window:
        require(summary['frames']==len(trace), 'extent changed')
    originals = defaultdict(list)
    for line in nav.splitlines():
        event = json.loads(line)
        topic = event['topic']
        if topic in TOPICS:
            payload = event['result'] if topic in (NAV,EXEC) else event
            originals[payload['stamp_ns'],topic].append(payload)
    seen = Counter()
    paths,raw_only = [],[]
    names = set()
    for r in rows:
        v,t = r['version'],r['topic']
        stamp = v*STEP
        seen[v,t] += 1
        name = filename(v,t,seen[v,t])
        require(v in frames and t in TOPICS and stamp==r['stamp_ns'] and
                r['file']==name and r['index']==seen[v,t], 'unexpected record')
        names.add(name)
        blob = (folder/name).read_bytes()
        raw = gzip.decompress(blob)
        require(digest(blob)==r['gzip_sha256'] and len(raw)==r['cdr_bytes']
                and digest(raw)==r['cdr_sha256'], 'changed CDR '+name)
        msg = deserialize_message(raw,types[t])
        require(stamp_of(t,msg)==stamp==trace[v-1]['stamp_ns'], 'wrong clock '+name)
        orig = originals[stamp,t][r['index']-1]
        if t=='ht':
            require(digest(serialize_message(msg))==orig['ht_sha256'] and len(msg.layers)==20
                    and list(msg.layers)==orig['layers'], 'HT mismatch '+name)
            if r['cdr_sha256']!=orig['ht_sha256']:
                raw_only.append(v)
        elif t=='path':
            route = check_path(msg,orig,originals[stamp,NAV][0],trace[v-1]['odom_xyz'])
            paths.append(dict(v=v,poses=route['poses'],length_xy_m=route['length_xy_m']))
        elif t=='odom':
            xyz,quat,yaw = pose_values(msg.pose.pose)
            require(msg.child_frame_id=='base_footprint' and xyz==orig['xyz']==trace[v-1]['odom_xyz']
                    and quat==orig['xyzw']==trace[v-1]['odom_xyzw'] and yaw==orig['yaw'],
                    'odometry mismatch '+name)
        else:
            require(json.loads(msg.data)==orig,'status order or value mismatch '+name)
    for v in frames:
        for t in TOPICS:
            require(seen[v,t]==len(originals[v*STEP,t])>0 and (t==EXEC or seen[v,t]==1),
                    f'incomplete coverage at {v} {t}')
    require(names=={f.name for f in folder.glob('*.cdr.gz')},'unindexed CDR')
    return dict(ok=True,full_run=not window,versions=[frames.start,frames.stop-1],samples=len(rows),
                counts=Counter(r['topic'] for r in rows),records_sha256=digest(log),
                navigation_sha256=digest(nav),trajectory_sha256=digest(trail),
                ht_padding_differences=raw_only,paths=paths)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('record','verify','window-check'))
    parser.add_argument('run',type=Path)
    parser.add_argument('capture',type=Path)
    cli = parser.parse_args()
    result = (record(cli.run,cli.capture) if cli.mode=='record'
              else verify(cli.run,cli.capture,cli.mode=='window-check'))
    print(json.dumps(result,indent=2,allow_nan=False))
    raise SystemExit(0 if result['ok'] else 2)
