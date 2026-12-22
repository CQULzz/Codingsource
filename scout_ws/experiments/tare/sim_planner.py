"""Opt-in replacement for the single Scout planner in the synchronized local AEDE experiment."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from math import hypot, isfinite, remainder, tau
import os
from pathlib import Path
import re
import resource
import signal
from time import monotonic, time_ns

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path as RosPath, OccupancyGrid
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String
from visualization_msgs.msg import MarkerArray

from scout_navigation.node import Planner, reliable
from scout_navigation.messages import stamp_ns, decode_grid, xytheta
from sim_bridge import SimBridge, TareEngine
from sim_native import DATA, Native, log, write
from sim_stream import DT, SimStream, SCENES
from waypoint_adapter import require

INTERVALS = 390


def pose_error(a, b):
    return hypot(a[0]-b[0],a[1]-b[1],remainder(a[2]-b[2],tau))


def physical_feedback(event, previous, scene):
    """Only an actual next-step readback may be bound to an issued route."""
    return bool(previous and event.get('scene')==scene and event.get('sync_nav') is True
                and type(event.get('source_version')) is int
                and event['source_version']==previous['version']
                and event.get('stamp_ns')==previous['stamp_ns']+DT
                and event.get('path_stamp_ns')==event.get('nav_ack_ns')==previous['stamp_ns']
                and event.get('state') in ('tracking','stopped','rejected','fault','reached'))


class BridgeJournal:
    """Hooks used only when the shared frozen Planner.publish/reject has study instrumentation."""
    def __init__(self, file):
        self.file = file

    def append(self, kind, **data):
        log(self.file,dict(kind='staged_'+kind,received_ns=time_ns(),**data))

    def issued(self, engine, row):
        require(engine.issued_ns==row['plan_ns']==row['stamp_ns'] and
                engine.issued_version==row['version']==engine.mission.version,'unbound staged publication')
        self.append('before_publish',stamp_ns=row['stamp_ns'],version=row['version'],
                    source_frame=row['tare']['source_frame'])


class TarePlanner(Planner):
    """Use Planner.publish and Planner.reject unchanged, with a three-topic input barrier."""
    def __init__(self, engine, scene, out):
        # Initialize the Node directly so the points reader exists before the executor
        # can discover the odom/HT pair. There is no second Engine or /goal_pose reader.
        Node.__init__(self,'scout_planner')
        require(self.context.get_domain_id()==77 and self.get_parameter('use_sim_time').value is True,
                'simulation time on local domain 77 required')
        self.e,self.scene,self.frame,self.sim = engine,scene,'map',True
        self.last,self.z,self.header,self.failed = 0,0.,None,False
        self.data,self.readback,self.deadline,self.hashes = {},None,None,{}
        self.out_folder,self.terminal = out,False
        self.decisions = (out/'decisions.jsonl').open('x')
        self.receipts = (out/'receipts.jsonl').open('x')
        self.log_order = BridgeJournal(self.receipts)
        self.create_subscription(PointCloud2,'/scout/points',lambda raw:self.take('points',raw,PointCloud2),
                                 reliable(3),raw=True)
        self.create_subscription(String,'/scout/execution_status',self.execution,reliable(12))
        self.out = {key:self.create_publisher(kind,'/scout/'+key,reliable()) for key,kind in [
            ('path',RosPath),('global_path',RosPath),('trajectory',RosPath),
            ('observed',OccupancyGrid),('untraversed',OccupancyGrid),('roadmap',MarkerArray),('goal',PoseStamped),
            ('exploration_targets',MarkerArray),('actions',String),('navigation_status',String)]}
        self.create_subscription(GridMap,'/scout/ht',lambda raw:self.take('ht',raw,GridMap),reliable(3),raw=True)
        self.create_subscription(Odometry,'/scout/odom',lambda raw:self.take('odom',raw,Odometry),reliable(3),raw=True)

    def issue_header(self):
        if not self.failed:
            require(not self.e.tare_bridge.native.cancelled(),'shutdown requested')
            require(self.deadline and monotonic()<self.deadline,'stale result after an overrun')
            require(self.get_clock().now().nanoseconds<=self.last,'simulator advanced during planning')
        return self.header

    def execution(self, msg):
        event = json.loads(msg.data)
        chosen = physical_feedback(event,self.e.previous_feedback,self.scene)
        log(self.receipts,dict(kind='execution',received_ns=time_ns(),candidate=chosen,event=event,raw=msg.data))
        if chosen:
            require(self.readback is None,'repeated execution receipt')
            self.readback = event
            self.try_frame()

    def take(self, key, raw, cls):
        received = time_ns()
        msg = deserialize_message(raw,cls)
        ns = stamp_ns(msg.header)
        require(not self.terminal,'controller advanced beyond the terminal observation')
        require(ns==self.last+DT and key not in self.data and msg.header.frame_id=='map',
                'repeated, stale, or out-of-sequence '+key)
        if self.deadline is None:
            self.deadline = monotonic()+105.
        self.data[key] = msg
        sig = self.hashes['/scout/'+key] = sha256(raw).hexdigest()
        log(self.receipts,dict(kind=key,stamp_ns=ns,received_ns=received,sha256=sig))
        self.try_frame()

    def try_frame(self):
        if len(self.data)!=3:
            return
        prev = self.e.previous_feedback
        # The bounded executor confirms a physical zero step after a refusal too.
        # Never let a fast GridMap consume that version before its readback.
        if prev and self.readback is None:
            return
        cloud,odom,grid = (self.data[k] for k in ('points','odom','ht'))
        measured = xytheta(odom.pose.pose)
        self.last = stamp_ns(grid.header)
        self.header = Header(frame_id='map',stamp=grid.header.stamp)
        self.z = odom.pose.pose.position.z
        require(all(self.count_publishers('/scout/'+k)==1 for k in
                    ('points','odom','ht','path','navigation_status','execution_status')),
                'unexpected publisher on the simulation graph')
        if self.readback is not None:
            require(pose_error(self.readback['entity_xyyaw'],measured)<2.e-7 and
                    self.e.execution_feedback(self.readback),'readback not bound to this measured pose')
        if prev and not prev['ok']:
            require(pose_error(measured,self.e.measured[:3])<2.e-7,'movement after an empty authorization')
        packet = decode_grid(grid)
        require('hard' in packet and 'fresh' in packet,'missing hard or fresh channels')
        hashes = self.hashes
        log(self.receipts,dict(kind='join',stamp_ns=self.last,received_ns=time_ns(),cdr_sha256=hashes,
                               consumed_readback=self.readback,prior_feedback=prev))
        v = odom.twist.twist.linear.x
        gear = (1 if v>0 else -1) if isfinite(v) and abs(v)>.025 else None
        self.e.prepare(cloud,odom)
        self.e.ingest(packet,measured,gear=gear)
        self.publish()
        row = self.e.last_row
        info = row['tare']
        log(self.receipts,dict(kind='issued',stamp_ns=self.last,received_ns=time_ns(),version=row['version'],
                               source_frame=info['source_frame'],ok=row['ok'],word=row['word']))
        log(self.decisions,dict(index=info['index'],stamp_ns=self.last,cloud_sha256=info['cloud_sha256'],
                                ht_sha256=hashes['/scout/ht'],cdr_sha256=hashes,tare=info,navigation=row,
                                path=self.e.path,published_ns=time_ns(),executed=None))
        if self.last==(INTERVALS+1)*DT:
            require(prev and prev['version']==INTERVALS and self.readback,'missing final readback')
            pending = self.out_folder/'.terminal.writing'
            write(pending,dict(index=row['version'],stamp_ns=self.last,
                  cloud_sha256=info['cloud_sha256'],cdr_sha256=hashes,measured_xyyaw=measured,
                  measured_cells=row['measured_cells'],prior_cells=row['prior_cells'],readback=self.readback,
                  decision_issued=True,controller_stop_required=True))
            # The collector treats existence as readiness. Publish only complete, durable evidence.
            for f in (self.decisions,self.receipts,self.e.tare_bridge.native.handle):
                f.flush()
                os.fsync(f.fileno())
            with pending.open('rb') as f:
                os.fsync(f.fileno())
            os.link(pending,self.out_folder/'terminal.json')
            pending.unlink()
            self.terminal = True
        self.data,self.readback,self.deadline,self.hashes = {},None,None,{}

    def stop_on_error(self, error):
        self.failed = True
        log(self.receipts,dict(kind='fault',received_ns=time_ns(),why=str(error),last=self.last,
                               pending=list(self.data)))
        if self.data:
            msg = next(iter(self.data.values()))
            self.last = stamp_ns(msg.header)
            self.header = Header(frame_id='map',stamp=msg.header.stamp)
            self.reject(error)

    def destroy_node(self):
        self.decisions.close()
        self.receipts.close()
        return super().destroy_node()


def main():
    cli = ArgumentParser(description=__doc__)
    cli.add_argument('--scene',choices=list(SCENES),required=True)
    cli.add_argument('--label',required=True)
    args = cli.parse_args()
    require(os.getenv('ROS_DOMAIN_ID')=='77' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
            and os.getenv('SCOUT_SIM_EVIDENCE') and os.getenv('SCOUT_SIM_TRACE_RECEIPTS')=='1'
            and os.getenv('SCOUT_SIM_OBSERVATION_LIMIT')==str(INTERVALS+1)
            and re.fullmatch('[a-zA-Z0-9_-]+',args.label),'requires an isolated, recorded AEDE window')
    out = DATA/args.label
    out.mkdir()
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    stream = SimStream(args.scene)
    write(out/'request.json',dict(scene=args.scene,source='live_aede',pid=os.getpid(),
                                  sim_evidence=os.environ['SCOUT_SIM_EVIDENCE'],domain=77))
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'],signal_handler_options=SignalHandlerOptions.NO)
    stopping = False
    def stop(*_):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT,stop)
    signal.signal(signal.SIGTERM,stop)
    try:
        with Native(out,args.scene,stream.pose,cancelled=lambda:stopping) as native:
            if stopping:
                return
            node = TarePlanner(TareEngine(SimBridge(stream,native)),args.scene,out)
            try:
                while rclpy.ok() and not stopping:
                    rclpy.spin_once(node,timeout_sec=.10)
                    if node.deadline and monotonic()>=node.deadline:
                        raise TimeoutError('incomplete scan, HT or same-source execution readback')
            except Exception as exc:
                if not stopping:
                    node.stop_on_error(exc)
                    raise
            finally:
                node.destroy_node()
    except InterruptedError:
        if not stopping:
            raise
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
