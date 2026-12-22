"""Convert AEDE rolling world returns to TARE input without applying a second transform."""
from hashlib import sha256
import json
from math import atan2, cos, dist, isfinite, remainder, sin, tau
from pathlib import Path
import struct

import numpy as np
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from scout_perception.messages import cloud as pack_cloud
from scout_navigation.messages import stamp_ns
from waypoint_adapter import require

DT = 100_000_000
AXIS = (.1725, 0., .84849)
ENV = Path('/mnt/data/lzz/Scout_project/home/lzz/Documents/Codex/2026-12-13/'
           'a-b-top1-top6-3/work/night_1215/env')
SCENES = {'indoor': 'qcap_in_q2', 'tunnel': 'longthrough_tu_a1'}
RIG = 'c47a79ba0b55f3e6040b28465e908f58234cc550d5dc27cb5f8ba901262624bb'
TABLE = '2c23448f0b76b82a23192e37f937ca354947a983afbfa617fb1b8e8486b86662'
RAY = np.dtype([('id','<u4'),('off','<u4'),('o','<f8',3),('d','<f8',3)])
HIT = np.dtype([('p','<f4',3),('id','<u4'),('off','<u4'),('o','<f4',3),('d','<f8')])
NAMES = 'x y z beam_id offset_ns origin_x origin_y origin_z range'.split()
FIELDS = [(name, i*4, dt, 1) for i,(name,dt) in enumerate(zip(NAMES,(7,7,7,6,6,7,7,7,8)))]


def digest(b):
    return sha256(b).hexdigest()


def optical(pose):
    x,y,z,yaw = pose
    return (x+AXIS[0]*cos(yaw),y+AXIS[0]*sin(yaw),z+AXIS[2])


def goal_for(xyz, axis):
    require(all(map(isfinite, xyz)) and len(xyz)==3, "invalid native waypoint")
    if dist(axis[:2],xyz[:2]) < 1.e-8:
        return None
    yaw = atan2(xyz[1]-axis[1], xyz[0]-axis[0])
    return (xyz[0]-AXIS[0]*cos(yaw), xyz[1]-AXIS[0]*sin(yaw), yaw)


class SimStream:
    """Consecutive start-of-scan poses for native TARE. Scout always uses end poses."""
    def __init__(self, scene, *, legacy=False):
        folder = ENV / SCENES[scene] / 'scenario'
        meta = json.loads((folder/'setup.json').read_bytes())
        raw = (folder/'rays.bin').read_bytes()
        require(meta['original_scene']==scene and meta['sensor']==RIG and meta['model']['start']==[0.,0.,0.]
                and digest(raw)==meta['table']==TABLE, 'scene or calibration mismatch')
        rays = np.frombuffer(raw,RAY)
        delta = rays['o']-AXIS
        require(len(rays)==48845 and np.max(np.abs(delta[:,2]))<1.e-12
                and np.max(np.abs(np.hypot(delta[:,0],delta[:,1])-.03498))<1.e-12, 'wrong optical axis')
        self.offsets = np.full(57600,-1,dtype=np.int64)
        self.offsets[rays['id']] = rays['off']
        self.pose = (0.,0.,float(meta['model']['z0']),0.)
        self.twist = (0.,0.)
        self.child = 'scout_sim/base_footprint' if legacy else 'base_footprint'
        self.index = 0

    def convert(self, cloud, odom):
        n = self.index+1
        end_ns = n*DT
        source_ns = end_ns-DT
        require(stamp_ns(cloud.header)==stamp_ns(odom.header)==end_ns and
                cloud.header.frame_id==odom.header.frame_id=='map' and odom.child_frame_id==self.child,
                'missing, stale, or misframed scan/odometry')
        require([(f.name,f.offset,f.datatype,f.count) for f in cloud.fields]==FIELDS
                and cloud.height==1 and not cloud.is_bigendian and cloud.is_dense and cloud.point_step==40
                and 0<cloud.width<=48845 and cloud.row_step==len(cloud.data)==40*cloud.width,
                'invalid AEDE world points')
        hits = np.frombuffer(cloud.data,HIT)
        ids = hits['id']
        require(ids[-1]<len(self.offsets) and np.all(ids[1:]>ids[:-1])
                and np.array_equal(hits['off'],self.offsets[ids]) and np.isfinite(hits['p']).all()
                and np.isfinite(hits['o']).all() and np.all((hits['d']>=.2)&(hits['d']<=15.)),
                'unknown beams, invalid time offsets or returns')
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        end = (p.x,p.y,p.z,remainder(2*atan2(q.z,q.w),tau))
        speed = (odom.twist.twist.linear.x,odom.twist.twist.angular.z)
        start = self.pose
        require(all(map(isfinite,(*end,*speed))) and abs(q.x)+abs(q.y)+abs(q.z*q.z+q.w*q.w-1.)<1.e-9
                and abs(end[2]-start[2])<1.e-9 and dist(end[:2],start[:2])<=.1000001
                and abs(remainder(end[3]-start[3],tau))<=.1570797 and (n>1 or dist(end,start)<1.e-9),
                'unexpected pose/velocity or non-stationary first frame')
        axis = optical(start)
        a = start[3]/2
        quat = (0.,0.,sin(a),cos(a))
        yaw = remainder(2*atan2(quat[2],quat[3]),tau)
        header = Header(frame_id='map')
        header.stamp.sec,header.stamp.nanosec = divmod(source_ns,10**9)
        sensor = Odometry(header=header,child_frame_id='sensor')
        t = sensor.pose.pose.position
        t.x,t.y,t.z = axis
        rot = sensor.pose.pose.orientation
        rot.x,rot.y,rot.z,rot.w = quat
        sensor.twist.twist.linear.x = self.twist[0]
        sensor.twist.twist.linear.y = self.twist[1]*AXIS[0]
        sensor.twist.twist.angular.z = self.twist[1]
        points = np.zeros((len(hits),4),dtype='<f4')
        points[:,:3] = hits['p']
        registered = pack_cloud(header,points)
        # Bind all fields used by the earlier CMU recording, including the source/delivery split.
        f = sha256(struct.pack('<cqq4dI',b'F',source_ns,end_ns,*axis,yaw,len(hits)))
        f.update(points)
        wire = [source_ns,end_ns,dict(xyz=axis,xyzw=quat,frame='world',child='rslidar'),
                'world_optical',digest(hits['p'].tobytes()),RIG,digest(ids.tobytes()),
                digest((source_ns+hits['off'].astype('<i8')).tobytes()),digest(hits['o'].tobytes())]
        row = dict(index=n,source_ns=source_ns,stamp_ns=end_ns,start_xyzyaw=start,end_xyzyaw=end,
                   axis_xyz=axis,end_axis_xyz=optical(end),start_twist=self.twist,points=len(hits),
                   cloud_sha256=digest(cloud.data),registered_sha256=digest(registered.data),
                   F=f.hexdigest(),wire=digest(json.dumps(wire,sort_keys=True,separators=(',',':')).encode()))
        self.pose,self.twist,self.index = end,speed,n
        return sensor,registered,row
