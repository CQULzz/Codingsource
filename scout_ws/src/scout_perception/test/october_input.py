"""Isolated read-only October ENU input adapter. No node startup, model, GPU, or actuation."""
from argparse import ArgumentParser
from collections import Counter, deque
from contextlib import closing
from hashlib import sha256
from pathlib import Path
import json
import sqlite3
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from rclpy.serialization import deserialize_message

from scout_perception.bag import matrix, time_ns, pose_at, xyz
from scout_perception.runtime import RAW

NAME='rosbag2_2026_10_28-17_00_43'
ROOT=RAW/'Documents/Codex/2026-12-13/a-b-top1-top6-3'
BAG=ROOT/'work/scout_review/oct_motion_v1'/NAME
META='8d27088c649999fee007f2c3f17d254ce01194a7fdd1d28f2437d52e51ddf464'
DB='8fac896f53e448c14205160e2d3772ce29e354516dbc048129fce3b693f8d7e7'
TOPICS={'/tf_static':TFMessage, '/robot_description':String,
        '/fixposition/odometry_enu':Odometry, '/rslidar_points':PointCloud2}
WHEELS=('front_left_wheel_link','front_right_wheel_link','rear_left_wheel_link','rear_right_wheel_link')
CHASSIS='scout_chassis_link'
KIT='sensor_kit_base_link'


def require(ok, field):
    if not ok:
        raise ValueError(field)


def digest(file):
    h=sha256()
    with file.open('rb') as f:
        for part in iter(lambda:f.read(2**20),b''):
            h.update(part)
    return h.hexdigest()


def static_matrix(origin):
    vals=lambda name:list(map(float,origin.get(name,'0 0 0').split()))
    a=np.eye(4)
    a[:3,:3]=Rotation.from_euler('xyz',vals('rpy')).as_matrix()
    a[:3,3]=vals('xyz')
    return a


def sensor_model(description, transforms):
    """Return POI to centred ground and ground to LiDAR, both from this recording only."""
    robot=ET.fromstring(description)
    joints={}
    for j in robot.findall('joint'):
        require(j.get('type')=='fixed','non-fixed URDF joint')
        pair=j.find('parent').get('link'),j.find('child').get('link')
        require(pair not in joints and pair in transforms,'missing or repeated recorded edge')
        joints[pair]=static_matrix(j.find('origin'))
        require(np.allclose(joints[pair],transforms[pair],atol=1.e-10,rtol=0),'URDF / TF mismatch')
    require(len(joints)==16 and set(transforms)==set(joints)|{('map','viewer')},'different static rig')
    require(len(set(b for a,b in joints))==len(joints),'multiple static parents')
    links={link.get('name'):link for link in robot.findall('link')}
    bottoms=[]
    wheels=[]
    for wheel in WHEELS:
        collision,=links[wheel].findall('collision')
        T=transforms[CHASSIS,wheel]@static_matrix(collision.find('origin'))
        radius=float(collision.find('geometry/cylinder').get('radius'))
        require(abs(T[2,2])<1.e-9 and radius>0,'non-horizontal or invalid wheel')
        bottoms.append(T[:3,3]-np.array([0.,0.,radius]))
        wheels.append(dict(name=wheel,center=T[:3,3].tolist(),radius=radius))
    bottom=np.asarray(bottoms)
    mean=bottom.mean(0)
    require(np.ptp(bottom[:,2])<1.e-9 and np.max(abs(mean[:2]))<1.e-9,'asymmetric ground reference')
    require((bottom[:2,0]>0).all() and (bottom[2:,0]<0).all() and
            (bottom[::2,1]>0).all() and (bottom[1::2,1]<0).all(),'wheel arrangement')
    foot=np.eye(4)
    foot[:3,3]=mean
    recorded=transforms['base_link',CHASSIS]@foot
    require(np.allclose(recorded[:3,:3],np.eye(3),atol=1.e-10,rtol=0) and
            abs(recorded[2,3])<1.e-9 and abs(recorded[1,3])<1.e-9,'ground inconsistent with recorded base')
    chassis_poi=transforms[CHASSIS,KIT]@transforms[KIT,'fixposition_link']@transforms['fixposition_link','FP_POI']
    kit_lidar=transforms[KIT,'rs_helios_link']@transforms['rs_helios_link','rslidar']
    chassis_lidar=transforms[CHASSIS,KIT]@kit_lidar
    poi_foot=np.linalg.inv(chassis_poi)@foot
    foot_lidar=np.linalg.inv(foot)@chassis_lidar
    poi_lidar=np.linalg.inv(transforms[KIT,'fixposition_link']@transforms['fixposition_link','FP_POI'])@kit_lidar
    require(np.allclose(poi_foot@foot_lidar,poi_lidar,atol=1.e-10,rtol=0),'chain closure')
    return poi_foot,foot_lidar,dict(urdf_fixed_edges=len(joints),wheels=wheels,
        urdf_sha256=sha256(description.encode()).hexdigest(),base_link_from_foot=recorded.tolist(),
        chassis_from_lidar=chassis_lidar.tolist(),poi_from_foot=poi_foot.tolist(),
        foot_from_lidar=foot_lidar.tolist(),poi_from_lidar=poi_lidar.tolist())


def verify(bag):
    bag=Path(bag)
    require(bag.name==NAME and digest(bag/'metadata.yaml')==META,'different recording metadata')
    file,=bag.glob('*.db3')
    require(digest(file)==DB,'database not bound to original recording')
    return file


def parse_cloud(cloud):
    require(cloud.header.frame_id=='rslidar' and not cloud.is_bigendian and
            (cloud.height,cloud.width,cloud.point_step,cloud.row_step)==(1800,32,32,1024),
            'wrong cloud schema')
    field={f.name:(f.offset,f.datatype,f.count) for f in cloud.fields}
    require(all(field[k]==v for k,v in dict(x=(0,7,1),y=(4,7,1),z=(8,7,1),channel=(14,4,1),
                                             time_stamp=(28,6,1)).items()),'wrong cloud fields')
    def read(offset,dtype):
        return np.ndarray((cloud.height,cloud.width),dtype=dtype,buffer=cloud.data,offset=offset,
                          strides=(cloud.row_step,cloud.point_step))
    ch=read(14,'<u2')
    require(np.array_equal(np.unique(ch),np.arange(32)),'different LiDAR channels')
    t=read(28,'<u4')
    return [int(t.min()),int(t.max())]


def _iterate(file, log):
    poses=deque(maxlen=50)
    queue=deque()
    transforms={}
    description=None
    calibration=None
    origin=None
    last_ns=-1
    db=sqlite3.connect(file.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    with closing(db):
        db.execute('PRAGMA query_only=ON')
        topics={i:k for i,k,t,fmt in db.execute('SELECT id,name,type,serialization_format FROM topics')
                if k in TOPICS and fmt=='cdr' and t==TOPICS[k].__module__.split('.')[0]+'/msg/'+TOPICS[k].__name__}
        require(len(topics)==len(TOPICS) and set(topics.values())==set(TOPICS),'topic types')
        for stamp,topic_id,data in db.execute('SELECT timestamp,topic_id,data FROM messages '
                                             'WHERE topic_id IN (?,?,?,?) ORDER BY timestamp,id',tuple(topics)):
            name=topics[topic_id]
            msg=deserialize_message(data,TOPICS[name])
            log['counts'][name]+=1
            if name=='/tf_static':
                require(calibration is None,'new static data after calibration')
                log['static_records'].append([stamp,sha256(data).hexdigest()])
                for t in msg.transforms:
                    key=(t.header.frame_id,t.child_frame_id)
                    require(key not in transforms,'duplicate static edge')
                    transforms[key]=matrix(t.transform.rotation,t.transform.translation)
                log['tf_keys']=sorted(transforms)
            elif name=='/robot_description':
                require(description is None,'new URDF')
                description=msg.data
                log['urdf_arrival']=stamp
            elif name=='/fixposition/odometry_enu':
                require((msg.header.frame_id,msg.child_frame_id)==('FP_ENU0','FP_POI'),'odometry frame')
                ns=time_ns(msg)
                require(not poses or ns>time_ns(poses[-1][0]),'unordered ENU')
                q=msg.pose.pose.orientation
                require(abs(np.linalg.norm([q.x,q.y,q.z,q.w])-1.)<1.e-4 and
                        np.isfinite(matrix(q,msg.pose.pose.position)).all(),'invalid ENU pose')
                log['enu'].append([ns,stamp,sha256(data).hexdigest()])
                poses.append((msg,stamp))
            else:
                require(calibration is not None,'missing calibration when scan received')
                ns=time_ns(msg)
                require(ns>last_ns,'unordered cloud')
                last_ns=ns
                log['cloud_headers'].append([ns,stamp,sha256(data).hexdigest()])
                queue.append((msg,stamp,len(log['cloud_headers'])))
            if calibration is None and description and transforms:
                poi_foot,foot_lidar,details=sensor_model(description,transforms)
                log['calibrated_arrival']=stamp
                log['model']=details
                calibration=(poi_foot,foot_lidar)
            while queue and len(poses)>=2 and time_ns(queue[0][0])<=time_ns(poses[-1][0]):
                cloud,arrival,idx=queue.popleft()
                ns=time_ns(cloud)
                require(time_ns(poses[0][0])<=ns,'unbracketed first point cloud')
                k=next(j for j in range(1,len(poses)) if time_ns(poses[j][0])>=ns)
                lo,hi=poses[k-1][0],poses[k][0]
                bracket=time_ns(lo),time_ns(hi)
                base=pose_at(lo,hi,ns)@calibration[0]
                if origin is None:
                    origin=base[:3,3].copy()
                base[:3,3]-=origin
                lidar=base@calibration[1]
                require(np.isfinite(base).all() and np.isfinite(lidar).all(),'nonfinite pose')
                log['paired'].append(dict(index=idx,ns=ns,arrival=arrival,bracket=bracket,
                    odom_arrivals=[poses[k-1][1],poses[k][1]],released=max(arrival,poses[k][1]),
                    base_xyz=base[:3,3].tolist(),lidar_xyz=lidar[:3,3].tolist()))
                yield cloud,base,lidar,origin.copy(),bracket
    require(not queue and len(log['paired'])==358 and len(log['enu'])==377,'different horizon')


def new_log():
    return dict(counts=Counter(),static_records=[],enu=[],cloud_headers=[],paired=[])


def frames(bag=BAG):
    """Drop-in tuple format for explicit tests only, with no production dispatch."""
    yield from _iterate(verify(bag),new_log())


def other_tf(file, model_edges):
    # Inventory recorded dynamic or vendor transforms without using them in odometry.
    counts=Counter()
    statics={}
    with closing(sqlite3.connect(file.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as db:
        for name,b in db.execute("""SELECT topics.name,data FROM messages JOIN topics ON topics.id=topic_id
            WHERE topics.name IN ('/tf','/fixposition/tf','/fixposition/tf_static') ORDER BY timestamp,messages.id"""):
            for t in deserialize_message(b,TFMessage).transforms:
                pair=t.header.frame_id,t.child_frame_id
                require(pair not in model_edges and pair[::-1] not in model_edges,'static calibration conflict')
                counts[(name,*pair)]+=1
                if name.endswith('tf_static'):
                    a=matrix(t.transform.rotation,t.transform.translation)
                    if pair in statics:
                        require(np.allclose(a,statics[pair],atol=1.e-9,rtol=0),'vendor static changed')
                    statics[pair]=a
    return [list(key)+[n] for key,n in sorted(counts.items())]


def audit(bag):
    file=verify(bag)
    result=new_log()
    result.update(db_sha256=DB,metadata_sha256=META,database=str(file),prior_input_reader=digest(
        Path('src/scout_perception/scout_perception/bag.py')))
    for scan,base,lidar,origin,bracket in _iterate(file,result):
        schema=dict(width=scan.width,height=scan.height,big_endian=scan.is_bigendian,
                    row_step=scan.row_step,point_step=scan.point_step,frame=scan.header.frame_id,
                    fields=[[f.name,f.datatype,f.offset,f.count] for f in scan.fields])
        if 'scan_schema' not in result:
            result['scan_schema']=schema
        require(result['scan_schema']==schema,'PointCloud2 schema changed')
        data=xyz(scan)
        count=int(np.isfinite(data).all(1).sum())
        require(len(data)==57600 and count>0,'invalid cloud')
        result['origin']=origin.tolist()
        result['paired'][-1].update(finite=count,points=len(data),native_point_time_bounds=parse_cloud(scan),
                                    payload_sha256=sha256(scan.data).hexdigest())
    result['other_transforms']=other_tf(file,set(result['tf_keys']))
    rows=result['paired']
    t=np.array([r['ns'] for r in rows])
    points=np.array([r['base_xyz'] for r in rows])
    prefix=points[:64,:2]
    dxy=np.linalg.norm(np.diff(points[:,:2],axis=0),axis=1)
    lag=np.array([r['released']-r['arrival'] for r in rows])
    odom=np.array([v[0] for v in result['enu']])
    require(np.all(np.diff(odom)==100000000),'non-100ms ENU')
    require(np.linalg.norm(prefix[63]-prefix[0])>=1.,'under 1m net first 64')
    offsets=np.array([r['native_point_time_bounds'][1] for r in rows])
    # Offset units are evaluated, never used to alter the measured scan timestamps.
    result['clock_check']=dict(
        enu_frame=['FP_ENU0','FP_POI'],stamp_source='PointCloud2.header.stamp',
        point_time_field='time_stamp',point_field_type='UINT32',point_unit_hypothesis='nanoseconds from scan header',
        offset_minus_next_dt_ns=np.percentile(offsets[:-1]-np.diff(t),[0,50,100]).tolist(),
        scans_with_min_tick_zero=sum(r['native_point_time_bounds'][0]==0 for r in rows),
        end_tick_bracketed_if_ns=int((t+offsets<=odom[-1]).sum()),
        cloud_bag_minus_header_ms=np.percentile([(r['arrival']-r['ns'])/1.e6 for r in rows],[0,50,100]).tolist(),
        enu_bag_minus_header_ms=np.percentile([(v[1]-v[0])/1.e6 for v in result['enu']],[0,50,100]).tolist())
    result['summary']=dict(first_cloud_ns=int(t[0]),last_cloud_ns=int(t[-1]),clouds=len(rows),
        enu=len(odom),max_odom_bracket_ns=max(b-a for a,b in (r['bracket'] for r in rows)),
        calibration_lead_to_first_arrival_ns=rows[0]['arrival']-result['calibrated_arrival'],
        first64_net_m=float(np.linalg.norm(prefix[63]-prefix[0])),full_net_m=float(np.linalg.norm(points[-1,:2])),
        full_polyline_m=float(dxy.sum()),cloud_dt_ms=np.percentile(np.diff(t)/1.e6,[0,50,100]).tolist(),
        first64_polyline_m=float(dxy[:63].sum()),max_step_m=float(dxy.max()),
        min_max_finite=[min(r['finite'] for r in rows),max(r['finite'] for r in rows)],
        waits_for_right_odom=int((lag>0).sum()),max_extra_wait_ns=int(lag.max()),
        point_time_max_range=[min(r['native_point_time_bounds'][1] for r in rows),
                              max(r['native_point_time_bounds'][1] for r in rows)])
    return result


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    result=audit(BAG)
    with args.output.open('x') as out:
        json.dump(result,out,allow_nan=False,separators=(',',':'))
    print(result['summary'])
