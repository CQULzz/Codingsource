"""One-core, read-only protocol preflight. No ROS context, launch service, CUDA or inference."""
from collections import Counter, defaultdict
from io import StringIO
from hashlib import sha256
from pathlib import Path
import json
import runpy
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node

import october_replay as ctl
from october_replay import OLD, TOOLS, PRIMARY, require, read, digest, source
import october_process as process


def offline():
    require(not rclpy.ok(),'ROS context already active')
    require(not any(k in sys.modules for k in ('torch','cupy','scout_perception.gpu')),'GPU module loaded')
    require('CLOCK_MONOTONIC' in time.get_clock_info('monotonic').implementation,'need common clock')


def commands():
    for name in ctl.ENTRY:
        path=TOOLS/name
        if path.suffix=='.py':
            compile(path.read_bytes(),str(path),'exec')
        else:
            subprocess.run(['bash','-n',str(path)],check=True)
    api=runpy.run_path(str(TOOLS/'october_replay.launch.py'))
    # Construct actions only, do not create a launch service or evaluate an action.
    spec=api['description'](ctl.PRE.parent)
    require(len(spec.entities)==3 and hasattr(Node,'get_subscriptions_info_by_topic') and
            hasattr(Node,'get_publishers_info_by_topic'),'Humble API or entrypoint')
    args={}
    for role in ('producer','planner'):
        argv=api['command'](role)
        require(argv[3:5]==[role,'--ros-args'] and Path(argv[2]).name=='october_process.py' and
                all(v=='-p' for v in argv[5::2]),'unexpected ROS arguments')
        args[role]=argv[6::2]
    require({'mode:=navigation','sim_prior:=false','default_goal:=auto','search_profile:=baseline',
             'policy:=pair','update_profile:=full','prefix_profile:=progress'}<=set(args['planner']),'planner')
    require({'source:=bag','bag:='+str(source.BAG),'weights:='+str(ctl.WEIGHTS),'sync_nav:=true',
             'max_frames:=0','rate:=1.0','step:=false','hold:=false','variance_profile:=t119',
             'terrain_profile:=flat'}<=set(args['producer']),'producer')
    require({k for k,v in process.SUBSCRIBERS.items() if process.ARCHIVE in v}==set(ctl.TYPES) and
            {k for k,v in process.SUBSCRIBERS.items() if process.AUDIT in v}==set(PRIMARY),'topic contract')
    return args


def archived_receipts():
    # Test only the transport contract on prior original CDRs. No historical packet is sent to ROS.
    rows=[json.loads(line) for line in (OLD/'frames.jsonl').read_text().splitlines()]
    require(len(rows)==ctl.old.N,'incomplete prior archive')
    groups=defaultdict(list)
    status={}
    for line in (OLD/'replay.jsonl').read_text().splitlines(keepends=True):
        item=json.loads(line)
        name=item['topic']
        if name not in PRIMARY:
            continue
        body=item['result'] if name=='navigation_status' else item
        ns=body['stamp_ns']
        groups[ns].append(line)
        if name=='navigation_status':
            status[ns]=body
    require(len(groups)==len(rows),'different audit frame count')
    locked=None
    success=[]
    states=Counter()
    accumulator=sha256()
    for n,row in enumerate(rows,1):
        ns=row['ns']
        require(row['frame']==n,'order')
        msgs=ctl.read_frame(OLD,row)
        state,locked=ctl.primary_status(row,msgs,bool(msgs['path'].poses),locked)
        require(state==status[ns],'primary result differs from raw status')
        seen=set()
        ctl.receive_primary(StringIO(''.join(reversed(groups[ns]))),seen,ns)
        require(seen==set(PRIMARY),'cannot tolerate reordered primary delivery')
        if state['ok']:
            success.append(n)
        states[state['status']]+=1
        accum=ctl.fingerprint(msgs['ht'],msgs['odom'])
        accumulator.update(json.dumps(accum,sort_keys=True).encode())
    require(success==[198] and rows[198]['state']=='hybrid_budget','prior authorization or cancellation')
    ns=rows[197]['ns']
    bundle=groups[ns]
    seen=set()
    ctl.receive_primary(StringIO(''.join(bundle[:-1])),seen,ns)
    require(len(seen)<len(PRIMARY),'missing event accepted')
    for bad in [bundle+bundle[:1],groups[rows[198]['ns']]]:
        try:
            ctl.receive_primary(StringIO(''.join(bad)),set(),ns)
        except ValueError as e:
            require('wrong stamp or duplicate' in str(e),'unexpected primary exception')
        else:
            raise ValueError('invalid event accepted')
    return dict(archive=str(OLD),frames=len(rows),raw_cdr=len(rows)*len(ctl.TYPES),states=states,authorized=success,
                reversed_primary_groups=len(rows),missing_incomplete=True,duplicate_rejected=True,wrong_stamp_rejected=True,
                index_sha256=digest(OLD/'frames.jsonl'),audit_sha256=digest(OLD/'replay.jsonl'),
                consumed_fields_sha256=accumulator.hexdigest())


def original_clouds():
    ref=ctl.inputs()
    first=read(ctl.PRE)
    offset=np.asarray(first['origin'])
    roll=sha256()
    for i,(row,packet) in enumerate(zip(ref,source.frames(),strict=True),1):
        scan=ctl.validate_pair(row,packet)
        require(np.array_equal(offset,packet[3]) and source.parse_cloud(scan)==row['native_point_time_bounds'],
                'ENU origin or native clock drift')
        roll.update(bytes.fromhex(row['payload_sha256']))
        for matrix in packet[1:3]:
            roll.update(np.asarray(matrix,'<f8').tobytes())
    require(i==ctl.N,'truncated input')
    return dict(clouds=i,head_pose_only=True,first_ns=ref[0]['ns'],last_ns=ref[-1]['ns'],
                db_sha256=source.DB,payload_and_poses_sha256=roll.hexdigest())


def main():
    offline()
    config=ctl.preflight()
    command=commands()
    real=original_clouds()
    previous=archived_receipts()
    offline()
    require(config['source_sha256']==ctl.provenance(),'drift during preflight')
    return dict(scope='Read-only offline contract. No ROS node, GPU inference, motion or October navigation.',
                config=config,commands=command,input=real,historical_protocol_test=previous,
                clock=time.get_clock_info('monotonic').implementation,
                endpoint_readers={n:sorted(v) for n,v in process.SUBSCRIBERS.items()})


if __name__=='__main__':
    print(json.dumps(main(),indent=2,allow_nan=False))
