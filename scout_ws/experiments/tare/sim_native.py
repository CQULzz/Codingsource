"""Synchronous, loopback-only original TARE + both native terrain processes in domain 81."""
import fcntl
from hashlib import sha256
import json
from math import dist
import os
from pathlib import Path
import signal
import subprocess
from time import monotonic

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.srv import GetParameters, ListParameters
from std_msgs.msg import Empty

from replay import (TARE, PREFIX, PLANNERS, terrain, mapped, digest, xyz, Odometry, PointCloud2,
                    RosPath, PointStamped, Bool, Float32, Int32MultiArray)
from scout_navigation.messages import stamp_ns
from sim_stream import optical, AXIS, RIG, TABLE
from waypoint_adapter import require, GROUP_TOPICS

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT/'evidence/tare'
TERRAIN = ('terrain_map','terrain_map_ext')
CONFIGS = dict(indoor='9ad02bf2ba6f4827146cd80c94a9ad50edce6cadd24fdd2eca650633b02c354e',
               tunnel='ab7f990fdb7a8ac71526899654a85775157a922436573a5138276dd9533259c4')
BINARIES = dict(native=PLANNERS['upstream'][1],
                terrain='65de6c09baa8b5206ef5df638dc847f3b50e75e1f9012e5bfa556ea6d66ff02d',
                extended='6e6de166267a798a4eec24642d4448e451aa0d3cc325fb6dc1727df5e79ec85b')
TOPICS = dict(terrain_map=PointCloud2,terrain_map_ext=PointCloud2,way_point=PointStamped,
              global_path=RosPath,local_path=RosPath,runtime=Float32,runtime_breakdown=Int32MultiArray,
              exploration_finish=Bool)


def write(path, values):
    path.write_text(json.dumps(values,allow_nan=False,indent=2)+'\n')


def log(handle, values):
    print(json.dumps(values,allow_nan=False,separators=(',',':')),file=handle,flush=True)


def terrain_hashes(msg):
    """Ignore PCL padding. Keep order-independent XYZI and the planner's >0.5 collision XYZ."""
    positions = {f.name:f.offset for f in msg.fields if f.datatype==7 and f.count==1}
    require(not msg.is_bigendian,'unexpected AEDE terrain endian')
    data = np.column_stack([np.ndarray((msg.height,msg.width),dtype='<f4',buffer=msg.data,
                            offset=positions[name],strides=(msg.row_step,msg.point_step)).ravel()
                            for name in ('x','y','z','intensity')])
    require(np.isfinite(data).all(),'nonfinite upstream terrain')
    def unordered(a):
        order = np.lexsort(a.T[::-1])
        return sha256(np.ascontiguousarray(a[order],dtype='<f4').tobytes()).hexdigest()
    collision = data[data[:,3]>.5,:3]
    return dict(data_sha256=sha256(msg.data).hexdigest(),xyzi_sha256=unordered(data),
                collision_xyz_sha256=unordered(collision),collision_points=len(collision))


def commands(scene):
    cfg = TARE/'src/config'/(scene+'.yaml')
    require(digest(cfg)==CONFIGS[scene], 'unrecognized YAML')
    native = [str(TARE/'build'/PLANNERS['upstream'][0]),'--ros-args','--params-file',str(cfg)]
    native += mapped('state_estimation_at_scan','registered_scan',*TERRAIN,*sorted(GROUP_TOPICS),
                     'global_path_full','old_global_path','to_nearest_global_subspace_path','exploration_path',
                     'start_exploration','momentum_activation_count','joy','reset_waypoint','navigation_boundary',
                     'sensor_coverage_planner/nogo_boundary','sensor_coverage_planner/coverage_boundary')
    cmd = dict(terrain=terrain('terrain_analysis','terrainAnalysis'),
               extended=terrain('terrain_analysis_ext','terrainAnalysisExt'),native=native)
    require({k:digest(Path(v[0])) for k,v in cmd.items()}==BINARIES,'unexpected ARM64 executable')
    return cmd


class Native:
    """Own DDS context, resource lock, request phases, process group and receipt journal."""
    def __init__(self, out, scene, initial_pose, cancelled=lambda:False):
        self.out,self.scene,self.initial = out,scene,initial_pose
        self.index,self.started = 0,monotonic()
        self.proc,self.pending = {},{}
        self.context = self.node = self.executor = self.lock = self.handle = None
        self.phase = 'startup'
        self.last_wall = -1
        self.axis = optical(initial_pose)
        self.last_source = None
        self.cancelled = cancelled

    def event(self, kind, **fields):
        row = dict(event=kind,index=self.index,elapsed_s=round(monotonic()-self.started,6),**fields)
        log(self.handle,row)
        return row

    def wait(self, condition, label, seconds=25.):
        end = monotonic()+seconds
        while not condition():
            if self.cancelled():
                raise InterruptedError('shutdown during '+label)
            for name,p in self.proc.items():
                require(p.poll() is None,f'{name} quit during {label}: {p.returncode}')
            if monotonic()>=end:
                raise TimeoutError(f'{label} at {self.index}, received {list(self.pending)}')
            self.executor.spin_once(timeout_sec=.025)

    def receive(self, topic, msg):
        kind = topic
        fields = {}
        if hasattr(msg,'header'):
            require(msg.header.frame_id=='map',f'unexpected {topic} frame')
            fields.update(stamp_ns=stamp_ns(msg.header),frame='map')
        if topic in TERRAIN:
            require(self.phase=='scan' and abs(fields['stamp_ns']-self.last_source)<=1,'unexpected terrain scan')
            fields.update(points=msg.height*msg.width,**terrain_hashes(msg))
        elif topic=='way_point':
            point = xyz(msg.point)
            require(fields['stamp_ns']>self.last_wall,'repeated native waypoint stamp')
            self.last_wall = fields['stamp_ns']
            fields.update(xyz=point)
            if self.phase=='startup':
                require(dist(point,(self.axis[0]+12.,*self.axis[1:]))<1.e-5,'unmatched 12 m startup')
                kind = 'startup_excluded'
            elif self.phase=='reset':
                require(dist(point,self.axis)<1.e-5,'reset acknowledgment differs from last sensor position')
                kind = 'reset_excluded'
        elif isinstance(msg,RosPath):
            fields.update(xyz=[xyz(p.pose.position) for p in msg.poses])
        elif isinstance(msg,Int32MultiArray):
            fields.update(ms=list(msg.data))
        else:
            fields.update(data=msg.data)
        require((kind in ('startup_excluded','reset_excluded') or topic in TERRAIN or
                 self.phase=='scan' and self.index>0 and self.index%5==0) and kind not in self.pending,
                f'unexpected/duplicate {kind} in phase {self.phase}')
        self.pending[kind] = self.event(kind,receipt_order=len(self.pending)+1,**fields)

    def send_pose(self, pose):
        for name,child in [('state_estimation','sensor'),('state_estimation_at_scan','sensor_at_scan')]:
            pose.child_frame_id = child
            self.pub[name].publish(pose)

    def start(self):
        require(os.getenv('ROS_LOCALHOST_ONLY')=='1' and os.getenv('RMW_IMPLEMENTATION')=='rmw_cyclonedds_cpp'
                and not any(os.getenv(k) for k in ('ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS','CYCLONEDDS_URI')),
                'local CycloneDDS only')
        self.lock = (DATA/'.domain81.lock').open('a')
        fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.handle = (self.out/'native.jsonl').open('x')
        cmd = commands(self.scene)
        env = dict(os.environ,ROS_DOMAIN_ID='81',ROS_LOCALHOST_ONLY='1')
        for k,sub in [('HOME','home'),('ROS_HOME','home'),('ROS_LOG_DIR','log'),('TMPDIR','tmp'),('XDG_CACHE_HOME','home')]:
            (self.out/sub).mkdir(exist_ok=True)
            env[k] = str(self.out/sub)
        self.context = Context()
        self.context.init(args=[],domain_id=81)
        self.node = node = rclpy.create_node('tare_cpu_handshake',context=self.context)
        require(node.context.get_domain_id()==81,'incorrect TARE domain')
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(node)
        until = monotonic()+.75
        self.wait(lambda:monotonic()>until,'domain discovery')
        require(set(node.get_node_names())=={node.get_name()},'domain 81 is in use')
        self.pub = {name:node.create_publisher(cls,PREFIX+name,5) for name,cls in
                    dict(state_estimation=Odometry,state_estimation_at_scan=Odometry,
                         registered_scan=PointCloud2,reset_waypoint=Empty).items()}
        for name,cls in TOPICS.items():
            node.create_subscription(cls,PREFIX+name,lambda msg,n=name:self.receive(n,msg),10)
        list_client = node.create_client(ListParameters,'/tare_planner_node/list_parameters')
        get = node.create_client(GetParameters,'/tare_planner_node/get_parameters')
        for name,command in cmd.items():
            with (self.out/(name+'.log')).open('xb') as log_file:
                self.proc[name] = subprocess.Popen(command,cwd=self.out,env=env,stdin=subprocess.DEVNULL,
                                                   stdout=log_file,stderr=subprocess.STDOUT)
            self.event('started',name=name,pid=self.proc[name].pid)
        manifest = dict(scene=self.scene,commands=cmd,binaries=BINARIES,config_sha256=CONFIGS[self.scene],
                        pids={k:p.pid for k,p in self.proc.items()},domain=81,prefix=PREFIX,axis=AXIS,
                        table=TABLE,sensor=RIG,source_pose='scan_start',stamp='scan_start',
                        period_ns=100000000,variant='upstream',intensity='zero_placeholder')
        write(self.out/'inputs.json',manifest)
        self.wait(lambda:self.pub['state_estimation_at_scan'].get_subscription_count()==1,'TARE pose reader')
        pose = Odometry()
        pose.header.frame_id = 'map'
        p = pose.pose.pose.position
        p.x,p.y,p.z = self.axis
        pose.pose.pose.orientation.w = 1.
        self.send_pose(pose)
        self.wait(lambda:self.pub['registered_scan'].get_subscription_count()==3
                  and self.pub['state_estimation'].get_subscription_count()==2
                  and self.pub['reset_waypoint'].get_subscription_count()==1
                  and all(node.count_publishers(PREFIX+n)==1 for n in TOPICS)
                  and node.count_subscribers(PREFIX+'terrain_map')==3
                  and node.count_subscribers(PREFIX+'terrain_map_ext')==2
                  and list_client.service_is_ready() and get.service_is_ready(),'native DDS graph')
        names = ['kAutoStart','kCheckTerrainCollision','kUseTerrainHeight','kUseMomentum']
        req = ListParameters.Request()
        req.depth = 0
        listed = list_client.call_async(req)
        received = get.call_async(GetParameters.Request(names=names))
        self.wait(lambda:listed.done() and received.done() and 'startup_excluded' in self.pending,'startup')
        declared = sorted(listed.result().result.names)
        params = {k:v.bool_value for k,v in zip(names,received.result().values) if v.type==1}
        require(params==dict(zip(names,[True,True,False,self.scene=='tunnel'])) and 'kUseFrontier' not in declared,
                'native configuration mismatch')
        require(not node.count_publishers('/way_point') and not node.count_publishers('/cmd_vel')
                and node.count_subscribers(PREFIX+'way_point')==1,'unexpected waypoint/control participant')
        write(self.out/'parameters.json',dict(effective=params,declared=declared))
        self.phase,self.pending = 'idle',{}
        self.event('ready',effective=params)
        return self

    def reset(self, feedback):
        require(self.phase=='idle' and self.index>=5,'invalid reset state')
        self.phase,self.pending = 'reset',{}
        self.event('reset_requested',feedback=feedback)
        self.pub['reset_waypoint'].publish(Empty())
        self.wait(lambda:'reset_excluded' in self.pending,'waypoint reset',seconds=8.)
        self.phase,self.pending = 'idle',{}

    def scan(self, sensor, registered, row):
        require(self.phase=='idle' and row['index']==self.index+1,'broken handshake')
        require(self.pub['registered_scan'].get_subscription_count()==3 and
                self.pub['state_estimation_at_scan'].get_subscription_count()==1 and
                self.node.count_subscribers(PREFIX+'way_point')==1,'native participants changed')
        self.index += 1
        self.axis,self.last_source = row['axis_xyz'],row['source_ns']
        self.phase,self.pending = 'scan',{}
        self.last_input = row
        self.event('input',**{k:v for k,v in row.items() if k!='index'})
        self.send_pose(sensor)
        self.pub['registered_scan'].publish(registered)
        needed = set(TERRAIN)
        if self.index%5==0:
            needed.update(GROUP_TOPICS)
        self.wait(lambda:self.pending.keys()==needed,'terrain and five-scan group',seconds=45.)
        self.phase = 'idle'
        return {k:v for k,v in self.pending.items() if k in GROUP_TOPICS}

    def __enter__(self):
        try:
            return self.start()
        except BaseException as exc:
            self.__exit__(type(exc),exc,None)
            raise

    def __exit__(self, typ, exc, tb):
        if exc is not None and self.handle:
            self.event('fault',phase=self.phase,why=str(exc),pending=list(self.pending))
        for p in self.proc.values():
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        forced = []
        for name,p in self.proc.items():
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                forced.append(name)
                p.terminate()
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait(timeout=3)
        if self.proc:
            codes = {k:p.returncode for k,p in self.proc.items()}
            write(self.out/'exit.json',dict(codes=codes,pids={k:p.pid for k,p in self.proc.items()},
                                             all_reaped=all(p.poll() is not None for p in self.proc.values()),
                                             forced=forced,all_clean_shutdown=not any(codes.values())))
        if self.executor:
            self.executor.shutdown()
        if self.node:
            self.node.destroy_node()
        if self.context and self.context.ok():
            self.context.shutdown()
        if self.handle:
            self.handle.close()
        if self.lock:
            self.lock.close()
