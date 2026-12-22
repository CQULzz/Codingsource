#!/usr/bin/env python3
"""Passive Garage transition CDR capture and offline, one-frame-at-a-time checks.

Only the record subcommand starts a ROS context. The independent tracker saves
the published command in RUN/commands. Do not attach another command reader.
"""
import argparse
from collections import Counter, defaultdict
import json
import math
import os
from pathlib import Path
import re
import signal
import struct
import sys
import time

G = Path(__file__).resolve().parents[1]
if str(G) not in sys.path:
    sys.path.insert(0, str(G))
from capture_ingress import (STEP, NAV, EXEC, check_path, digest, header_ns, interfaces,
                             local_only, pose_values, require, stamp_of, write_new)

NODE = 'garage_transition_capture'
TOPICS = ('points', 'odom', 'ht', 'path', NAV, EXEC)
FAULT = 'refusal'
CMD = 'planar_trajectory'
LIMIT = 320
SESSION = re.compile(r'/scout_sim/run_[0-9a-f]{16}')


def names(session):
    require(isinstance(session, str) and SESSION.fullmatch(session), 'invalid private Garage session')
    return {**{t: '/scout/'+t for t in TOPICS}, FAULT: session+'/refusal'}


def types():
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory
    return dict(interfaces(), points=PointCloud2, refusal=String, planar_trajectory=JointTrajectory)


def wire_stamp(topic, raw):
    """Cheap CDR1 indexing, independently rechecked with ROS typed deserialization offline."""
    require(raw[:2] == b'\x00\x01', 'expected little-endian CDR1')
    if topic in (NAV, EXEC, FAULT):
        n, = struct.unpack_from('<I', raw, 4)
        require(n > 0 and 8+n <= len(raw) and raw[7+n] == 0, 'bad string length')
        text = raw[8:7+n].decode('utf-8')
        if topic == FAULT:
            return None, text  # std_msgs/String has no simulator stamp
        obj = json.loads(text)
        require(isinstance(obj, dict) and type(obj['stamp_ns']) is int, 'bad status')
        return obj['stamp_ns'], None
    sec, ns, size = struct.unpack_from('<iII', raw, 4)
    frame = b'scout_sim/base_footprint\0' if topic == CMD else b'map\0'
    require(size == len(frame) and raw[16:16+size] == frame and ns < 10**9, 'bad header')
    return sec*10**9 + ns, None


def store(folder, ledger, sequence, topic, raw, wall, monotonic):
    """Keep undecodable or out-of-order payloads too, with their original arrival index."""
    label = f'{sequence:06d}_{topic}.cdr'
    with (folder/label).open('xb') as out:
        out.write(raw)
    stamp = version = reason = error = None
    try:
        stamp, reason = wire_stamp(topic, raw)
        if stamp is not None:
            require(stamp % STEP == 0 and 0 < stamp <= LIMIT*STEP, 'off-grid or out-of-range stamp')
            version = stamp//STEP
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
    row = dict(seq=sequence, topic=topic, stamp_ns=stamp, version=version, file=label,
               cdr_sha256=digest(raw), cdr_bytes=len(raw), received_ns=wall,
               monotonic_ns=monotonic, refusal=reason, error=error)
    ledger.write(json.dumps(row, allow_nan=False, separators=(',', ':'))+'\n')
    return row


def published(run):
    rows, errors = {}, []
    for path in sorted((run/'commands').glob('*')):
        try:
            require(path.is_file() and re.fullmatch(r'[0-9]{6}\.cdr', path.name), 'unrecognized file')
            v = int(path.stem)
            raw = path.read_bytes()
            ts, _ = wire_stamp(CMD, raw)
            require(1 <= v <= LIMIT and ts == (v-1)*STEP, 'wrong original command clock')
            rows[v] = dict(stamp_ns=ts, cdr_bytes=len(raw), cdr_sha256=digest(raw), file=path.name)
        except Exception as exc:
            errors.append([path.name, str(exc)])
    return rows, errors


def coverage(rows, expected, cmd):
    counts, last = Counter(), {}
    reversals, malformed, faults = [], [], []
    for row in rows:
        t, v = row['topic'], row['version']
        if row['error'] or (t not in TOPICS and t != FAULT):
            malformed.append([row['seq'], t, row['error']])
        elif t == FAULT:
            faults.append(dict(seq=row['seq'], received_ns=row['received_ns'],
                               stamp_ns=None, reason=row['refusal'], file=row['file']))
        else:
            counts[v,t] += 1
            if v < last.get(t,0):
                reversals.append([row['seq'], t, last[t], v])
            last[t] = v
    for v in cmd:
        counts[v,CMD] += 1
    extent = max([expected or 0, 0]+[v for v,t in counts])
    gaps, multiples, repeated, complete = [], [], [], 0
    for v in range(1,extent+1):
        closed = True
        for t in (*TOPICS,CMD):
            n = counts[v,t]
            if not n:
                gaps.append([v,t])
                closed = False
            elif n > 1:
                if t == EXEC:
                    repeated.append([v,n])
                else:
                    multiples.append([v,t,n])
                    closed = False
        if closed and complete == v-1:
            complete = v
    return dict(frames=expected, last=last, extent=extent, last_complete=complete, gaps=gaps,
                duplicates=multiples, execution_multiplicity=repeated, per_topic_reversals=reversals,
                malformed=malformed, refusals=faults, command_versions=sorted(cmd),
                samples=len(rows), counts=dict(Counter(r['topic'] for r in rows)))


def summarize(run, folder, stop, error):
    raw = (folder/'records.jsonl').read_bytes()
    rows = [json.loads(line) for line in raw.splitlines()]
    cmd, command_errors = published(run)
    total = finish = finish_error = None
    if (run/'finish.log').is_file():
        try:
            receipt = (run/'finish.log').read_bytes()
            require(receipt.startswith(b'GARAGE_DONE '), 'bad finish marker')
            details = json.loads(receipt[len(b'GARAGE_DONE '):])
            n = details['frames']
            require(type(n) is int and 0 < n <= LIMIT and details['stamp_ns'] == n*STEP,
                    'invalid final count or clock')
            finish, total = digest(receipt), n
        except Exception as exc:
            finish_error = f'{type(exc).__name__}: {exc}'
    detail = coverage(rows, total, cmd)
    ready = folder/'ready.json'
    ok = (not error and not command_errors and stop == 'run_finished' and ready.is_file()
          and total is not None and detail['extent'] == detail['last_complete'] == total
          and not any(detail[k] for k in ('malformed','refusals','per_topic_reversals','duplicates','gaps')))
    return dict(ok=ok, stop=stop, error=error, finish_error=finish_error, finish_sha256=finish,
                ready_sha256=digest(ready.read_bytes()) if ready.is_file() else None,
                records_sha256=digest(raw), commands={str(v):info for v,info in cmd.items()},
                command_errors=command_errors, **detail)


def record(run, folder, session):
    local_only()
    topics = names(session)
    require(not run.exists() and not folder.exists(), 'run and capture must both be new')
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    schema = types()
    folder.mkdir(mode=0o700, parents=True, exist_ok=False)
    node = stop = error = draining = None
    last, seq = 0., 0

    def sig(number, _):
        nonlocal stop, draining
        stop = signal.Signals(number).name
        if draining is None:
            draining = time.monotonic()

    def callback(topic):
        def take(raw):
            nonlocal seq,last
            seq += 1
            store(folder,ledger,seq,topic,raw,time.time_ns(),time.monotonic_ns())
            last = time.monotonic()
        return take

    for s in (signal.SIGINT,signal.SIGTERM):
        signal.signal(s,sig)
    try:
        with (folder/'records.jsonl').open('x',buffering=1) as ledger:
            rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
            node = Node(NODE,namespace='/',use_global_arguments=False,enable_rosout=False,
                        start_parameter_services=False)
            require(node.get_namespace()=='/' and node.get_name()==NODE, 'observer node remapped')
            for t, name in topics.items():
                qos = QoSProfile(depth=16,reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.VOLATILE if t==FAULT else DurabilityPolicy.TRANSIENT_LOCAL)
                sub = node.create_subscription(schema[t],name,callback(t),qos,raw=True)
                require(sub.topic_name==name, 'observer subscription remapped')
            write_new(folder/'ready.json',dict(ready=True, pid=os.getpid(),domain=79,localhost_only=True,
                      session=session, node_name=NODE,namespace='/',topics=list(topics.values()),
                      script_sha256=digest(Path(__file__).read_bytes()),time_ns=time.time_ns()))
            while rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.1)
                now = time.monotonic()
                if draining is None and (run/'finish.log').is_file():
                    stop, draining = 'run_finished', now
                if draining is not None:
                    if now-max(draining,last)>1.5:
                        break
                    if now-draining>8.:
                        error = 'drain_timeout'
                        break
    except Exception as exc:
        error = f'{type(exc).__name__}: {exc}'
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    report = summarize(run,folder,stop,error)
    write_new(folder/'summary.json',report)
    return report


def index(folder, run, partial=False):
    summary = json.loads((folder/'summary.json').read_bytes())
    require(summary==summarize(run,folder,summary['stop'],summary['error']),
            'journal, receipt, or command digests changed')
    require(partial or summary['ok'], 'incomplete capture, inspect summary or request prefix only')
    ready = json.loads((folder/'ready.json').read_bytes())
    require(ready['ready'] and ready['node_name']==NODE and ready['namespace']=='/'
            and ready['localhost_only'] and ready['domain']==79
            and ready['topics']==list(names(ready['session']).values())
            and ready['script_sha256']==digest(Path(__file__).read_bytes()), 'invalid recorder identity')
    records = defaultdict(list)
    files = set()
    for i,line in enumerate((folder/'records.jsonl').read_bytes().splitlines(),1):
        r = json.loads(line)
        require(r['seq']==i and r['topic'] in (*TOPICS,FAULT)
                and r['file']==f"{i:06d}_{r['topic']}.cdr", 'unexpected file or sequence')
        records[r['version'],r['topic']].append(r)
        files.add(r['file'])
    require(files=={p.name for p in folder.glob('*.cdr')}, 'unindexed or missing raw files')
    return summary,records


def read_row(folder, row):
    raw = (folder/row['file']).read_bytes()
    require(len(raw)==row['cdr_bytes'] and digest(raw)==row['cdr_sha256'], 'CDR changed '+row['file'])
    if not row['error']:
        require(wire_stamp(row['topic'],raw)==(row['stamp_ns'],row['refusal']), 'stamp changed '+row['file'])
    return raw


def frame_reader(folder, run, allow_partial=False):
    """Yield CDR bytes in simulation order. A command in frame v was issued at (v-1)*STEP."""
    folder,run = Path(folder),Path(run)
    summary, records = index(folder,run,allow_partial)
    for v in range(1,summary['last_complete']+1):
        entry = summary['commands'][str(v)]
        raw = (run/'commands'/entry['file']).read_bytes()
        require(digest(raw)==entry['cdr_sha256'] and wire_stamp(CMD,raw)[0]==(v-1)*STEP,'bad command')
        item = dict(version=v,stamp_ns=v*STEP,planar_trajectory=raw)
        for t in TOPICS:
            payloads = tuple(read_row(folder,r) for r in records[v,t])
            item[t] = payloads if t==EXEC else payloads[0]
        yield item


def check_command(msg,stamp):
    require(header_ns(msg.header)+STEP==stamp and msg.header.frame_id=='scout_sim/base_footprint'
            and list(msg.joint_names)==['signed_distance_m','yaw_rad'] and len(msg.points)==1,
            'command header, timestamp or names')
    p = msg.points[0]
    require(p.time_from_start.sec==0 and p.time_from_start.nanosec==STEP
            and len(p.positions)==2 and not any(len(a) for a in (p.velocities,p.accelerations,p.effort)),
            'command layout')
    d,a = p.positions
    require(math.isfinite(d+a) and not (d and a) and abs(d)<=.10000001 and abs(a)<=math.pi/20+1.e-8,
            'unexpected command')
    return d,a


def check_payload(topic, raw, stamp, schema):
    from rclpy.serialization import deserialize_message
    msg = deserialize_message(raw,schema[topic])
    if topic==CMD:
        check_command(msg, stamp)
    elif topic==FAULT:
        require(stamp is None and wire_stamp(topic,raw)==(None,msg.data),'invalid refusal')
    else:
        require(stamp_of(topic,msg)==stamp and wire_stamp(topic,raw)[0]==stamp,'typed clock mismatch')
        if topic=='points':
            fields = ('x','y','z','beam_id','offset_ns','origin_x','origin_y','origin_z','range')
            require([(a.name,a.offset,a.datatype,a.count) for a in msg.fields]==
                    [(name,i*4,6 if i in (3,4) else 8 if i==8 else 7,1) for i,name in enumerate(fields)]
                    and msg.height==1 and 0<msg.width<=48845 and msg.point_step==40 and not msg.is_bigendian
                    and msg.is_dense and msg.row_step==len(msg.data)==40*msg.width,'cloud layout')
        elif topic=='ht':
            require(len(msg.layers)==len(msg.data)==20 and len(set(msg.layers))==20 and 'me' in msg.layers
                    and all(len(layer.data)==241*241 for layer in msg.data)
                    and abs(msg.info.resolution-.04)<1.e-7,'HT layout')
        elif topic=='odom':
            require(msg.child_frame_id=='base_footprint','invalid child frame')
            pose_values(msg.pose.pose)
    return msg


def audited_reference(run):
    expected = defaultdict(list)
    digest_files = {}
    for name in ('navigation.jsonl','trajectory.jsonl'):
        path = run/name
        if not path.is_file():
            digest_files[name] = None
            continue
        data = path.read_bytes()
        digest_files[name] = digest(data)
        for line in data.splitlines():
            event = json.loads(line)
            topic = event['topic'] if name=='navigation.jsonl' else 'trajectory'
            if topic in (*TOPICS,'trajectory'):
                payload = event['result'] if topic in (NAV,EXEC) else event
                expected[payload['stamp_ns'],topic].append(payload)
    return expected,digest_files


def check_authorization(v,tr,previous,statuses):
    stamp = v*STEP
    d,a = tr['signed_m'],tr['turn_rad']
    require(any(s['state']==tr['state'] and s['reason']==tr['reason']
                and s['path_stamp_ns']==tr['source_plan_ns'] and s['nav_ack_ns']==tr['nav_ack_ns']
                and s['entity_xyyaw']==[tr['map_x'],tr['map_y'],tr['yaw']] for s in statuses),
            'no matching execution feedback')
    if v==1:
        require(not d and not a, 'initial scan moved')
    else:
        require(previous is not None and previous['version']==v-1 and
                tr['nav_ack_ns']==stamp-STEP and tr['source_version']==v-1, 'previous acknowledgement missing')
        if d or a:
            require(previous['ok'] and previous['path_poses']>0 and tr['source_plan_ns']==stamp-STEP
                    and tr['state']=='tracking', 'motion without an approved path')


def compare(v, msgs, expected, previous):
    """Check the passive subscriber against the independent audit and actual entity receipt."""
    from rclpy.serialization import serialize_message
    stamp = v*STEP
    require(len(expected[stamp,'trajectory'])==1, 'missing or duplicate entity receipt')
    tr = expected[stamp,'trajectory'][0]
    nav = json.loads(msgs[NAV].data)
    statuses = [json.loads(m.data) for m in msgs[EXEC]]
    if expected[stamp,EXEC]:
        require(statuses==expected[stamp,EXEC], 'execution status payload mismatch')
    if expected[stamp,NAV]:
        require(nav==expected[stamp,NAV][0], 'navigation status payload mismatch')
    cloud,od,ht = (msgs[t] for t in ('points','odom','ht'))
    require(digest(cloud.data)==tr['cloud_sha256'] and cloud.width==tr['points'], 'cloud changed')
    if expected[stamp,'points']:
        require(cloud.width==expected[stamp,'points'][0]['points'], 'independent cloud width')
    xyz,q,yaw = pose_values(od.pose.pose)
    require(xyz==tr['odom_xyz'] and q==tr['odom_xyzw']
            and math.dist(xyz,[tr['map_x'],tr['map_y'],tr['z']])<=2.e-7,
            'odometry or entity differs')
    if expected[stamp,'odom']:
        o=expected[stamp,'odom'][0]
        require(xyz==o['xyz'] and q==o['xyzw'] and yaw==o['yaw'], 'independent odometry')
    canonical = digest(serialize_message(ht))
    if expected[stamp,'ht']:
        h = expected[stamp,'ht'][0]
        require(canonical==h['ht_sha256'] and list(ht.layers)==h['layers'], 'HT canonical hash mismatch')
    require(len(msgs['path'].poses)==nav['path_poses'], 'path count versus navigation acknowledgement')
    path = None
    if expected[stamp,'path']:
        path = check_path(msgs['path'],expected[stamp,'path'][0],nav,xyz)
    d,a = check_command(msgs[CMD],stamp)
    require((d,a)==(tr['signed_m'],tr['turn_rad']), 'published command differs from receipt')
    check_authorization(v,tr,previous,statuses)
    return nav,path,canonical


def verify(run,folder):
    """Read both closed and incomplete archives. Check a complete prefix and every retained tail byte."""
    from rclpy.serialization import deserialize_message
    run,folder = Path(run),Path(folder)
    summary, by_key = index(folder,run,partial=True)
    schema = types()
    complete = summary['last_complete']
    issues = []
    hashes = {}
    verified, first_no, first_fault, prior = 0,None,None,None
    padding, counted, observer_mismatches = [], Counter(), []
    report = dict(full_run=summary['ok'],frames=summary['frames'],last_complete=complete,
                  script_sha256=digest(Path(__file__).read_bytes()),
                  summary_sha256=digest((folder/'summary.json').read_bytes()),
                  records_sha256=summary['records_sha256'],stop=summary['stop'],
                  gaps=summary['gaps'],duplicates=summary['duplicates'],refusals=summary['refusals'],
                  command_errors=summary['command_errors'],malformed=summary['malformed'],
                  receipt_error=summary['error'],per_topic_reversals=summary['per_topic_reversals'])
    try:
        expected,hashes=audited_reference(run)
    except Exception as exc:
        issues.append([None,'independent journal',str(exc)])
        expected=defaultdict(list)
    for frame in frame_reader(folder,run,allow_partial=True):
        v,ts = frame['version'],frame['stamp_ns']
        messages={}
        try:
            for t in (*TOPICS,CMD):
                raw = frame[t]
                if t==EXEC:
                    messages[t] = [check_payload(t,b,ts,schema) for b in raw]
                    counted[t]+=len(raw)
                else:
                    messages[t] = check_payload(t,raw,ts,schema)
                    counted[t]+=1
            for name in TOPICS:
                primary = len(messages[EXEC]) if name==EXEC else 1
                other = len(expected[ts,name])
                if primary!=other:
                    observer_mismatches.append([v,name,primary,other])
            nav,path,canonical = compare(v,messages,expected,prior)
            if digest(frame['ht'])!=canonical:
                padding.append(v)
            if first_no is None and nav['ok'] is False:
                first_no = dict(version=v,stamp_ns=ts,status=nav.get('status'),why=nav.get('why'))
            for msg in messages[EXEC]:
                verdict = json.loads(msg.data)
                if first_fault is None and verdict['state']=='fault':
                    first_fault = dict(version=v,stamp_ns=ts,reason=verdict['reason'])
            prior=nav
            verified+=1
        except Exception as exc:
            issues.append([v,'closed frame',str(exc)])
            prior=json.loads(messages[NAV].data) if NAV in messages else None
    for (v,t),rows in by_key.items():
        if v is not None and v<=complete:
            continue
        for row in rows:
            try:
                raw=read_row(folder,row)
                if not row['error']:
                    check_payload(t,raw,row['stamp_ns'],schema)
                    counted[t]+=1
            except Exception as exc:
                issues.append([v,row['file'],str(exc)])
    for v in summary['command_versions']:
        if v>complete:
            try:
                raw=(run/'commands'/f'{v:06d}.cdr').read_bytes()
                check_command(deserialize_message(raw,schema[CMD]),v*STEP)
                counted[CMD]+=1
            except Exception as exc:
                issues.append([v,CMD,str(exc)])
    if summary['ok']:
        extra=[(t,k) for (k,t),items in expected.items() if items and (k%STEP!=0 or k<=0 or k>complete*STEP)]
        if extra:
            issues.append([None,'independent out-of-range records',extra])
    report.update(ok=bool(summary['ok'] and verified==complete and not issues and not first_fault
                          and not observer_mismatches),
                  capture_complete=summary['ok'],independent_observer_counts=observer_mismatches,
                  finish_error=summary['finish_error'],
                  reference_sha256=hashes,verified_frames=verified,checked_messages=counted,
                  issues=issues,first_navigation_rejection=first_no,first_execution_fault=first_fault,
                  ht_padding_differences=padding,
                  command_source='Tracker post-publish serialization. Original command stamp is one step before feedback.',
                  scope='Transport, receipts, and authorization only. Sensor geometry and task success require separate checks.')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['record','verify'])
    p.add_argument('run',type=Path)
    p.add_argument('capture',type=Path)
    p.add_argument('--session')
    args=p.parse_args()
    try:
        result=(record(args.run,args.capture,args.session) if args.mode=='record' else verify(args.run,args.capture))
    except Exception as exc:
        result=dict(ok=False,error=f'{type(exc).__name__}: {exc}')
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False),flush=True)
    return 0 if result['ok'] else 2


if __name__=='__main__':
    sys.exit(main())
