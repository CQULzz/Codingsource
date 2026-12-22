"""Choose an untouched compatible recording using input metadata and timing only."""
from contextlib import closing
from hashlib import sha256
from pathlib import Path
import json
import sqlite3
import struct
import yaml

import numpy as np
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from rclpy.serialization import deserialize_message

from scout_perception.bag import frames, time_ns, xyz, matrix
from scout_perception.runtime import RAW

REQUIRED={'/tf_static':'tf2_msgs/msg/TFMessage','/fixposition/odometry_enu':'nav_msgs/msg/Odometry',
          '/rslidar_points':'sensor_msgs/msg/PointCloud2'}
CHAIN=('FP_POI','base_footprint','base_link','sensor_kit_base_link','rs_helios_link','rslidar')
ORDER=('rosbag2_2026_10_28-17_00_43','rosbag2_2026_09_01-16_38_58','rosbag2_2026_09_01-16_35_48')
PREFIX=64


def header(raw):
    if raw[:2]!=b'\x00\x01':
        raise ValueError('Expected little-endian CDR')
    sec,nsec,length=struct.unpack_from('<iII',raw,4)
    return int(sec)*10**9+nsec,raw[16:16+length-1].decode('ascii')


def check(folder):
    file=folder/'metadata.yaml'
    meta=yaml.safe_load(file.read_text())['rosbag2_bagfile_information']
    topics={t['topic_metadata']['name']:t for t in meta['topics_with_message_count']}
    valid=all(topics.get(k,{}).get('message_count',0)>0 and topics[k]['topic_metadata']['type']==v
              for k,v in REQUIRED.items())
    row=dict(folder=str(folder),metadata_sha256=sha256(file.read_bytes()).hexdigest(),usable=False,
             duration_s=meta['duration']['nanoseconds']/1.e9,
             raw_topic_counts={k:topics.get(k,{}).get('message_count',0) for k in REQUIRED})
    if not valid or len(meta['relative_file_paths'])!=1 or meta['storage_identifier']!='sqlite3':
        return dict(row,reason='required topic, type or single SQLite storage absent')
    db=folder/meta['relative_file_paths'][0]
    row['db_bytes']=db.stat().st_size
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as c:
        tf={}
        for data, in c.execute("""SELECT data FROM messages JOIN topics ON topics.id=topic_id
                                 WHERE topics.name='/tf_static' ORDER BY messages.timestamp,messages.id"""):
            for t in deserialize_message(data,TFMessage).transforms:
                key=t.header.frame_id,t.child_frame_id
                if key not in zip(CHAIN,CHAIN[1:]):
                    continue
                mat=matrix(t.transform.rotation,t.transform.translation)
                if key in tf and not np.allclose(mat,tf[key],rtol=0.,atol=1.e-8):
                    return dict(row,reason='changing static calibration')
                tf[key]=mat
        missing=[key for key in zip(CHAIN,CHAIN[1:]) if key not in tf]
        if missing:
            return dict(row,reason='incompatible static transform chain',missing=missing)
        row['static_chain']=CHAIN
        row['matrices']=[tf[k].tolist() for k in zip(CHAIN,CHAIN[1:])]
        # PointCloud2 payloads are never unpacked beyond the header here.
        heads=[header(r[0]) for r in c.execute("""SELECT substr(data,1,96) FROM messages
               JOIN topics ON topics.id=topic_id WHERE topics.name='/rslidar_points'
               ORDER BY messages.timestamp,messages.id""")]
        if any(f!='rslidar' for t,f in heads):
            return dict(row,reason='non-rslidar cloud frame')
        times=np.array([t for t,f in heads])
        odoms=[]
        for data, in c.execute("""SELECT data FROM messages JOIN topics ON topics.id=topic_id
                                 WHERE topics.name='/fixposition/odometry_enu' ORDER BY messages.timestamp,messages.id"""):
            od=deserialize_message(data,Odometry)
            if od.header.frame_id!='FP_ENU0' or od.child_frame_id!='FP_POI':
                return dict(row,reason='alternate ENU frame')
            stamp=time_ns(od)
            if odoms and stamp<=odoms[-1][0]:
                continue
            pose=od.pose.pose
            base=matrix(pose.orientation,pose.position)@tf[CHAIN[0],CHAIN[1]]
            if not np.isfinite(base).all():
                return dict(row,reason='non-finite measured odometry')
            odoms.append((stamp,base[:3,3]))
        t=np.asarray([s for s,q in odoms])
        j=np.searchsorted(t,times,side='left')
        js=np.clip(j,1,len(t)-1)
        accepted=(j>0)&(j<len(t))&(t[js]-t[js-1]<=250000000)
        tick=times[accepted]
        row.update(unique_odometry_stamps=len(t),clouds_bracketed_by_stamp=len(tick),
                   first_raw_stamp_ns=int(times[0]),cloud_deltas_ms=np.percentile(
                       np.diff(times)/1e6,[0,50,100]).tolist(),odom_deltas_ms=np.percentile(
                       np.diff(t)/1e6,[0,50,100]).tolist())
        if len(tick)<PREFIX or np.min(np.diff(times))<=0:
            return dict(row,reason='insufficient paired scans or disordered point stamps')
        section=np.array([q[:2] for s,q in odoms if tick[0]<=s<=tick[PREFIX-1]])
        distance=float(np.linalg.norm(section[-1]-section[0]))
        row['prefix_odom_xy_displacement_m']=distance
        row['prefix_largest_bracket_ms']=float((t[js]-t[js-1])[accepted][:PREFIX].max()/1e6)
        if distance<1.:
            return dict(row,reason='under 1 m measured displacement in 64-scan prefix')
    # Validate one true frame through the production input reader. No GPU or HT.
    scan,base,lidar,origin,bracket=next(frames(folder))
    data=xyz(scan)
    row.update(first_valid_stamp_ns=time_ns(scan),first_bracket_ns=bracket,
        first_frame_point_count=len(data),first_frame_finite_points=int(np.isfinite(data).all(axis=1).sum()),
        first_payload_sha256=sha256(scan.data).hexdigest(),first_base_from_lidar=(np.linalg.inv(base)@lidar).tolist(),
        first_valid_index_1based=int(np.searchsorted(times,time_ns(scan)))+1)
    row['usable']=bool(np.isfinite(data).all(axis=1).any() and np.isfinite(base).all()
                       and np.isfinite(lidar).all() and time_ns(scan) in tick)
    return row


def main():
    oct_dir=RAW/'Documents/Codex/2026-12-13/a-b-top1-top6-3/work/scout_review/oct_motion_v1'
    checked=[check((oct_dir if label.startswith('rosbag2_2026_10') else RAW)/label) for label in ORDER]
    selected=next(r['folder'] for r in checked if r['usable'])
    return dict(protocol='Inputs only. Different date first, then most recent September recording other than the original. Use single-file native chain, valid ENU timing, and at least one metre of displacement in first 64 bracketed raw scans.',
        notes='Two September alternatives are same-date recordings. Venue independence is not established. No terrain, path or HT result entered the selection. Only the first usable input cloud was decoded for an accepted recording.',
        source_fields=list(REQUIRED),prefix=PREFIX,selected=selected,candidates=checked,
        command=f'ros2 launch scout_bringup replay.launch.py bag:={selected} domain_id:=86 rviz:=false hold:=false sync_nav:=true goal:=auto search_profile:=baseline max_frames:={PREFIX} record:="$run.jsonl"')


if __name__=='__main__':
    print(json.dumps(main(),indent=2,allow_nan=False))
