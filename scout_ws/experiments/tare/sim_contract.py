"""Offline component checks on retained TARE outputs. Never joins them into a trial trajectory."""
from collections import defaultdict
from contextlib import closing
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
import sqlite3
import sys
from types import SimpleNamespace

import rclpy.utilities
from rclpy.serialization import deserialize_message, serialize_message
from scout_navigation.messages import path
from scout_navigation.node import record
from nav_msgs.msg import Odometry
from sim_native import ROOT, DATA
from sim_planner import TarePlanner, physical_feedback
from sim_live_check import check, exact, verify_bridge
from sim_stream import DT

CAP = ROOT/'evidence/sim/tunnel_120_capture'
sys.path.insert(0,str(CAP))
import budget
import check_receipts
import packet_store as store
import stage
import stage_planner


def rejected(call):
    try:
        call()
    except (ValueError, RuntimeError, AssertionError) as exc:
        return str(exc)
    raise AssertionError('incorrect input passed')


def archived_rows():
    """The nonstationary historical trajectory must never stand in for an executed TARE action."""
    old = ROOT/'evidence/sim/indoor_farwirecmu01/observations/observations_0.db3'
    plans = list(map(json.loads,(DATA/'sim_cpu02/decisions.jsonl').read_text().splitlines()))
    with closing(sqlite3.connect(old.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
        for row in plans:
            n = row['index']
            nav = row['navigation']
            for topic in (store.ODOM,store.HT):
                raw, = db.execute('''SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                    WHERE t.name=? ORDER BY m.id LIMIT 1 OFFSET ?''',(topic,n-1)).fetchone()
                check(sha256(raw).hexdigest()==row['cdr_sha256'][topic],'archived CDR changed')
                stamp,_ = store._decode(topic,raw,len(plans))
                check(stamp==n*DT,'observation stamp')
                if topic==store.ODOM:
                    od = deserialize_message(raw,Odometry)
            route = path(od.header,row['path'],od.pose.pose.position.z)
            verdict = record(nav)
            action = record({k:nav[k] for k in ('stamp_ns','plan_ns','version','ok','word')})
            decoded = {}
            for topic,m in ((store.PATH,route),(store.NAV,verdict),(store.ACTIONS,action)):
                b = serialize_message(m)
                t,decoded[topic] = store._decode(topic,b,len(plans))
                check(t==n*DT,'command stamp')
                if topic==store.PATH:
                    geometry = check_receipts._path(b,t)
                    check(len(geometry)==len(route.poses),'route shape')
                    check_receipts._geometry(geometry,nav['word'],nav['measured_pose'],n)
                if topic==store.NAV:
                    check(check_receipts._string(b)==verdict.data.encode(),'navigation JSON changed')
            store._check_join(n*DT,decoded[store.NAV],decoded[store.PATH],decoded[store.ACTIONS])
            budget.check_report(nav,n*DT,nav['measured_pose'],len(route.poses))
            yield row,route,verdict


def exercise(frame, path_first, *, terminal=False):
    """Invoke the staged subscriber callbacks only. No executor, ROS context, world, or fake measurement."""
    row,route,verdict = frame
    nav = row['navigation']
    n = row['index']
    emitted = []
    compiled = {'__name__':'offline_contract'}
    exec(stage.render(ROOT/'src/scout_sim/scripts/execute_path.py'),compiled)
    base = compiled['Execution']
    class Handlers:
        on_path,on_nav,clear,report = base.on_path,base.on_nav,base.clear,base.report
    cls = compiled['bounded'](Handlers,compiled['next_motion'],compiled['planar'],compiled['ns'],None)
    obj = cls.__new__(cls)
    obj.scene,obj.sync,obj.max_path_age = 'indoor',True,3.
    obj.path_msg,obj.status_raw = None,None
    obj.plan,obj.ok,obj.index = None,None,0
    obj.path_time,obj.ack = -1,-1
    obj.route = []
    obj.state,obj.reason = 'idle','awaiting_path'
    obj.pose = obj.entity_pose = tuple(nav['measured_pose'][:3])
    obj.measured = n*DT
    obj.outgoing = StringIO()
    obj.status_pub = SimpleNamespace(publish=lambda msg:emitted.append(msg))
    # Isolate the two callback branches without pretending to execute intervening steps.
    obj.gate = budget.Budget(391)
    obj.gate.locked = terminal
    callbacks = [(obj.on_path,route),(obj.on_nav,verdict)]
    for fn,arg in (callbacks if path_first else reversed(callbacks)):
        fn(arg)
    check(obj.status_raw==verdict.data and obj.path_msg is route,'missing path or verdict')
    wire = [store._decode(store.EXEC,serialize_message(m),391)[1] for m in emitted]
    check([m.data for m in emitted]==obj.outgoing.getvalue().splitlines(),'feedback payload order')
    if terminal:
        check(not emitted and obj.plan is None and obj.ack==-1 and not obj.route,'late terminal motion')
    elif not nav['ok']:
        check(len(wire)==2 and obj.path_time==obj.ack==n*DT and not obj.route,'missing double stop')
        check('source_version' not in wire[0] and wire[1]['source_version']==n,'wrong feedback source')
        check(all(not physical_feedback(e,nav,'indoor') for e in wire),'premature same-stamp feedback')
        follow = check_receipts._Follower('indoor')
        check(n==1 and follow.advance(dict(stamp_ns=DT,odom_xyyaw=obj.pose,x=obj.pose[0],y=obj.pose[1],
                                          yaw=obj.pose[2]),[],wire)==(0.,0.),'empty authorization moved')
    else:
        check(len(wire)==1 and obj.route and obj.ack==obj.path_time==n*DT,'no accepted route')
    return dict(index=n,terminal_branch=terminal,path_first=path_first,ok=nav['ok'],
                statuses=[e['reason'] for e in wire],source_versions=[e.get('source_version') for e in wire])


def old_refusals():
    """An independent non-TARE controller archive contains actual consecutive zero steps."""
    folder = ROOT/'evidence/sim/indoor_door_probe01'
    events = defaultdict(list)
    with (folder/'audit.jsonl').open() as f:
        for row in map(json.loads,f):
            if row['topic']=='execution_status':
                e = row['result']
                events[e['stamp_ns']//DT].append(e)
    with (folder/'trajectory.jsonl').open() as f:
        poses = list(map(json.loads,f))
    follow = check_receipts._Follower('indoor')
    follow.state,follow.reason,follow.index = 'tracking','path_received',1
    for n in range(939,947):
        q,nxt = poses[n-1:n+1]
        nav = nxt['source_status']
        check(not nav['ok'] and nav['version']==n and nav['path_poses']==0,'expected historical refusal')
        follow.readback(q,events[n],False)
        step = follow.advance(q,[],events[n][1:])
        check(step==(0.,0.),'nonzero step')
        check_receipts._motion(q,nxt,*step)
        eligible = [e for e in events[n]+events[n+1] if physical_feedback(e,nav,'indoor')]
        if n==946:
            # The old observer missed the last feedback despite the controller-side entity row.
            check(not events[947] and not eligible,'missing tail was interpolated')
            continue
        check(eligible==[events[n+1][0]] and eligible[0]['state']=='stopped','wrong zero-step feedback')
        check(exact(eligible[0]['entity_xyyaw'],[nxt['x'],nxt['y'],nxt['yaw']]),'wrong readback')
    return dict(source=folder.name,versions=[939,946],zero_steps=8,excluded_same_stamp_stops=16,
                accepted_next_readbacks=7,missing_audit_versions=[947],executed_by_tare=False)


def inspect():
    frames = list(archived_rows())
    cases = [exercise(frames[k],first,terminal=locked) for k in (0,4)
             for first in (False,True) for locked in (False,True)]
    first = frames[0][0]['navigation']
    gate = budget.Budget(391)
    gate.authorize(0,0.,0.)
    gate.readback(DT)
    gate.accept(DT,first['measured_pose'],first,0)
    invalid_move = rejected(lambda:gate.authorize(DT,.04,0.))
    gate.authorize(DT,0.,0.)
    check(gate.published==2,'refusal must allow one zero step')
    dummy = SimpleNamespace(data=dict(points=True,odom=True,ht=True),e=SimpleNamespace(previous_feedback=first),
                            readback=None)
    TarePlanner.try_frame(dummy)  # Cannot consume even a full triple until the prior zero step is signed.
    wrong = rejected(lambda:store._check_join(DT,first,1))
    wrong_source = rejected(lambda:verify_bridge(DATA/'sim_cpu02',DATA,10,{},[],[]))
    controller = stage.render(ROOT/'src/scout_sim/scripts/execute_path.py')
    planner = stage_planner.render(ROOT/'src/scout_navigation/scout_navigation/node.py')
    code = (CAP/'supervisor.py').read_text()
    specialist = (CAP/'tare_control.py').read_text()
    common = dict(split_journal=code.count("bridge.out/'receipts.jsonl' if bridge else root/'planning_order.jsonl'")==2,
                  bridge_verify='bridge.check.verify_bridge(bridge.out,root,count,frames,nav,sent)' in code,
                  bridge_budget="count==391 and policy=='tare'" in code,
                  wait_for_bridge="(bridge.out/'terminal.json').is_file()" in code,
                  postseal_journal="file_hash(journal)==proof['journal_sha256']" in code,
                  dedicated_collect="collect(arm,cmd,env,COUNT,'tare',node,rclpy,bridge=bridge)" in specialist,
                  native_cleanup='native=native_exit(bridge)' in specialist,
                  closed_validation="bridge.check.validate(bridge.out,feedback/'terminal.json')" in specialist)
    check(all(common.values()),'review supervisor source changes')
    refusals = old_refusals()
    check(rclpy.utilities.g_default_context is None,'unexpected default ROS context')
    return dict(scope='Independent retained rows and in-memory callbacks only. No DDS, motion or trial seal.',
                source='sim_cpu02',archived_odom_ht_matches=len(frames),
                navigation_path_action_cdr_rows=len(frames),checks=cases,
                additional_negatives=dict(refused_motion=invalid_move,wrong_path=wrong,wrong_budget=wrong_source,
                                          full_triple_waits_after_zero=True),
                historical_feedback=refusals,supervisor_source_checks=common,default_ros_context=False,
                staged_controller=sha256(controller).hexdigest(),
                staged_planner=sha256(planner).hexdigest(),
                source_sha256={p.name:sha256(p.read_bytes()).hexdigest() for p in
                               [CAP/f for f in ('budget.py','stage_planner.py','packet_store.py','check_receipts.py',
                                                'supervisor.py','tare_control.py')]+[Path(__file__).with_name(n) for n in
                               ('sim_contract.py','sim_live_check.py','sim_planner.py','sim_tare.launch.py')]})


if __name__=='__main__':
    print(json.dumps(inspect(),allow_nan=False,indent=2))
