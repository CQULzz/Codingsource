"""One inference process, shared by read-only replay and isolated simulation."""
from collections import OrderedDict
import json
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from sensor_msgs.msg import PointCloud2
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from . import bag, messages, recording
from .runtime import RAW, WEIGHTS


class Perception(Node):
    def __init__(self):
        super().__init__('scout_perception')
        self.source = self.declare_parameter('source','bag').value
        if self.source not in ('bag','sim'):
            raise ValueError('source must be bag or sim')
        self.recording_name = self.declare_parameter('recording','september').value
        spec = recording.resolve(self.recording_name)
        requested_bag = self.declare_parameter('bag','').value
        if self.source == 'sim':
            if self.recording_name != 'september':
                raise ValueError('recording:=october is only available for source:=bag')
            self.bag_path = requested_bag or str(spec['bag'])
        else:
            self.bag_path = recording.validate(self.recording_name,
                                              requested_bag or spec['bag'])
        weights = self.declare_parameter('weights',str(WEIGHTS)).value
        self.rate = self.declare_parameter('rate',1.).value
        self.limit = self.declare_parameter('max_frames',0).value
        self.hold = self.declare_parameter('hold',True).value
        self.sync_nav = self.declare_parameter('sync_nav',False).value
        self.step = self.declare_parameter('step',False).value
        self.step_from = self.declare_parameter('step_from',0).value
        if self.step and self.source != 'bag':
            raise ValueError('step is only available for bag replay')
        if type(self.step_from) is not int or self.step_from < 0:
            raise ValueError('step_from must be a nonnegative integer')
        self.waiting_step = False
        self.awaiting_ns = None
        self.ack = None
        if not math.isfinite(self.rate) or self.rate <= 0 or self.limit < 0:
            raise ValueError('rate must be positive and max_frames nonnegative')
        self.count = 0
        qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # A navigation ACK does not guarantee that a slower independent
        # recorder has received the same large map. Keep a bounded history
        # only for synchronised bag replay. Live and simulation streams are
        # still latest-only, as are the other output topics.
        ht_qos = (QoSProfile(depth=8,durability=DurabilityPolicy.TRANSIENT_LOCAL)
                  if self.source=='bag' and self.sync_nav else qos)
        self.ht = self.create_publisher(GridMap,'/scout/ht',ht_qos)
        self.elevation = self.create_publisher(PointCloud2,'/scout/elevation',qos)
        self.get_logger().info('Loading CUDA mapper and original HT8 weights. First NVRTC compilation may take a minute.')
        from .gpu import Pipeline
        variance_profile = self.declare_parameter('variance_profile','auto').value
        terrain_profile = self.declare_parameter('terrain_profile','flat').value
        self.engine = Pipeline(RAW,weights,simulation=self.source=='sim',variance_profile=variance_profile,
                               terrain_profile=terrain_profile)
        self.get_logger().info(json.dumps(self.engine.info))
        if self.source == 'bag':
            self.points = self.create_publisher(PointCloud2,'/scout/points',qos)
            self.odom = self.create_publisher(Odometry,'/scout/odom',qos)
            self.clock_pub = self.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
            self.tf = TransformBroadcaster(self)
            if self.step:
                self.create_service(Trigger,'/scout/next_frame',self.advance)
            if self.sync_nav:
                self.status = self.create_subscription(String, '/scout/navigation_status',
                                                       self.on_status, qos)
        else:
            self.pairs = OrderedDict()
            self.create_subscription(Odometry,'/scout/odom',lambda m:self.receive('od',m),4)
            self.create_subscription(PointCloud2,'/scout/points',lambda m:self.receive('pc',m),4)

    def advance(self, request, response):
        response.success = self.waiting_step
        if self.waiting_step:
            self.waiting_step = False
            response.message = f'Advancing to frame {self.count+1}'
        else:
            response.message = 'No pending frame. Wait for the current frame or check end of bag.'
        return response

    def on_status(self, msg):
        row = json.loads(msg.data)
        if self.awaiting_ns is not None and row.get('stamp_ns') == self.awaiting_ns:
            if row.get('status') == 'input_rejected':
                raise RuntimeError(f"Planner rejected map {self.awaiting_ns}: {row.get('why')}")
            self.ack = row['stamp_ns']

    def wait_for(self, condition, label):
        notify = time.monotonic() + 5.
        while rclpy.ok() and not condition():
            rclpy.spin_once(self, timeout_sec=.1)
            if time.monotonic() >= notify:
                self.get_logger().warning(f'Waiting for {label}. Playback is paused, no frames skipped.')
                notify = time.monotonic() + 10.
        return rclpy.ok()

    def input_frames(self):
        """Return the selected installed reader without constructing a GPU engine."""
        return recording.frames(self.recording_name, self.bag_path)

    def receive(self,key,msg):
        ns = bag.time_ns(msg)
        if ns <= self.engine.last or (self.limit and self.count>=self.limit):
            return
        if msg.header.frame_id != 'map':
            raise ValueError('Expected registered simulation data in map')
        pair = self.pairs.setdefault(ns,{})
        pair[key] = msg
        while len(self.pairs)>12:
            self.pairs.popitem(last=False)
        if len(pair) == 2:
            self.pairs.pop(ns,None)
            if pair['od'].child_frame_id != 'base_footprint':
                raise ValueError('Unexpected simulation base frame')
            pose = pair['od'].pose.pose
            self.process(pair['pc'],bag.matrix(pose.orientation,pose.position))

    def process(self, scan, base, lidar=None):
        start = time.perf_counter()
        ns = bag.time_ns(scan)
        hdr = Header(frame_id='map',stamp=scan.header.stamp)
        origins = messages.origins(scan) if self.source=='sim' else None
        packet, world, metrics = self.engine.step(ns,bag.xyz(scan),base,lidar,origins=origins)
        if self.source=='bag':
            self.clock_pub.publish(Clock(clock=hdr.stamp))
            od,tf = messages.odom_tf(hdr,base)
            self.tf.sendTransform(tf)
            self.odom.publish(od)
            self.points.publish(messages.cloud(hdr,world))
        self.elevation.publish(messages.elevation(hdr,packet))
        self.ht.publish(messages.grid(hdr,packet))
        self.count += 1
        metrics.update(frame=self.count,source=self.source,process_publish_ms=round((time.perf_counter()-start)*1e3,3))
        self.get_logger().info(json.dumps(metrics))

    def replay(self):
        if self.sync_nav:
            ready = lambda: (self.count_publishers('/scout/navigation_status') == 1 and
                             self.ht.get_subscription_count() > 0 and self.odom.get_subscription_count() > 0)
            if not self.wait_for(ready, 'one navigation status publisher and input subscriptions'):
                return
        last = previous = None
        for scan,base,lidar,origin,span in self.input_frames():
            if not rclpy.ok():
                return
            ns = bag.time_ns(scan)
            if last is not None and self.step and (self.step_from == 0 or self.count >= self.step_from):
                self.waiting_step = True
                self.get_logger().info(f'Paused after frame {self.count}. Call /scout/next_frame to advance.')
                while self.waiting_step and rclpy.ok():
                    rclpy.spin_once(self,timeout_sec=.1)
            elif last is not None:
                delay = (ns-last)/1e9/self.rate - (time.monotonic()-previous)
                while delay>0 and rclpy.ok():
                    rclpy.spin_once(self,timeout_sec=min(delay,.05))
                    delay = (ns-last)/1e9/self.rate - (time.monotonic()-previous)
            else:
                self.get_logger().info(json.dumps(dict(bag=self.bag_path,enu_origin_m=origin.tolist(),
                                                       first_ns=ns,interpolation_ns=span)))
            if not rclpy.ok():
                return
            last,previous = ns,time.monotonic()
            self.awaiting_ns = ns
            self.process(scan,base,lidar)
            if self.sync_nav:
                if not self.wait_for(lambda: self.ack == ns, f'planner response for {ns}'):
                    return
                self.get_logger().info(json.dumps(dict(ack_ns=ns, frame=self.count,
                    process_to_ack_ms=round((time.monotonic()-previous)*1e3,3))))
            else:
                rclpy.spin_once(self,timeout_sec=0.)
            self.awaiting_ns = None
            if self.limit and self.count>=self.limit:
                break
        if not self.count:
            raise RuntimeError('No frames with actual TF and bracketed ENU poses')
        self.get_logger().info(f'Replay completed {self.count} GPU frames. Hold={self.hold}')


def main():
    rclpy.init()
    node = None
    try:
        node = Perception()
        if node.source == 'bag':
            node.replay()
        if (node.hold or node.source=='sim') and rclpy.ok():
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
