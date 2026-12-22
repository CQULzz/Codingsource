"""Read-only ROS listener for matched registered HT and odometry on local domain 86.

Run before replay, without a simulator or vehicle controller. Diagnostic packets
contain only published scores. Masked neural-network outputs are not available.
"""
from argparse import ArgumentParser
from hashlib import sha256
import json
import os
from pathlib import Path
from time import monotonic

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from scout_navigation.messages import decode_grid, xytheta, stamp_ns
from scout_perception.bag import matrix


class Capture(Node):
    def __init__(self,folder):
        super().__init__('scout_replay_ingress_observer')
        self.folder=folder
        self.pending={}
        self.last=-1
        self.count=0
        self.changed=monotonic()
        qos=QoSProfile(depth=8,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GridMap,'/scout/ht',lambda m:self.accept('ht',m),qos)
        self.create_subscription(Odometry,'/scout/odom',lambda m:self.accept('odom',m),qos)

    def accept(self,kind,msg):
        ns=stamp_ns(msg.header)
        pair=self.pending.setdefault(ns,{})
        if ns<=self.last or kind in pair or msg.header.frame_id!='map' or len(self.pending)>12:
            raise ValueError('Invalid stamp, frame, or unmatched inputs')
        pair[kind]=msg
        if len(pair)<2:
            return
        self.pending.pop(ns)
        self.last=ns
        ht,odom=pair['ht'],pair['odom']
        if odom.child_frame_id!='base_footprint':
            raise ValueError('Unexpected pose frame')
        p=decode_grid(ht)
        approved=p['me']&p['v']&~p['ob']
        if not np.all(np.isfinite(p['s'])==approved[None]) or np.any(p['hard']&~p['ob']):
            raise ValueError('Invalid wire grid masks')
        pose=odom.pose.pose
        base=matrix(pose.orientation,pose.position)
        self.count+=1
        path=self.folder/f'frame_{self.count:04}.npz'
        with path.open('xb') as stream:
            np.savez_compressed(stream,**p,base=base,root_m=xytheta(pose))
        print(json.dumps(dict(ns=ns,frame=self.count,measured=int(p['me'].sum()),scored=int(approved.sum()),
                              npz_sha256=sha256(path.read_bytes()).hexdigest(),
                              grid_sha256=sha256(serialize_message(ht)).hexdigest(),
                              odom_sha256=sha256(serialize_message(odom)).hexdigest())),flush=True)
        self.changed=monotonic()


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--frames',type=int,default=64)
    args=parser.parse_args()
    if (os.getenv('ROS_DOMAIN_ID')!='86' or os.getenv('ROS_LOCALHOST_ONLY')!='1'
            or os.getenv('ROS_DISCOVERY_SERVER') or args.frames<=0):
        raise ValueError('Use the isolated local replay domain and a positive observation budget')
    args.directory.mkdir(exist_ok=False)
    rclpy.init(args=[])
    node=Capture(args.directory)
    try:
        print(json.dumps(dict(ready=True,frames=args.frames,domain_id=86)),flush=True)
        while rclpy.ok() and node.count<args.frames:
            rclpy.spin_once(node,timeout_sec=.5)
            if monotonic()-node.changed>120:
                raise TimeoutError('No complete pair received in 120 seconds')
        if node.count!=args.frames or node.pending:
            raise ValueError('Incomplete observed prefix')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
