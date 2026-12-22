"""Offline, direct CDR spot checks around the initial policy change. No inference or ROS nodes."""
from pathlib import Path
import json
import zipfile
from hashlib import sha256
from math import isfinite,dist,cos,sin
import sys
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from scout_navigation.messages import decode_grid,xytheta

folder=Path(sys.argv[1]).resolve()
old=Path(__file__).resolve().parents[1]/'indoor_door_probe01'
decision=json.loads((folder/'comparison.json').read_text())
fork=decision['first_choice_divergence']
window=set(range(718,736))|set(range(max(1,(fork or 721)-3),(fork or 721)+15))
runs={}
for source in (old,folder):
    idx=json.loads((source/'rejection_cdr.json').read_text())
    trace=list(map(json.loads,(source/'trajectory.jsonl').open()))
    check=json.loads((source/'integrity.json').read_text())
    assert check['every_raw_message_sha256_and_stamp_checked'] and check['all_file_hashes_match']
    changes=[]
    with zipfile.ZipFile(source/'rejection_cdr.zip') as z:
        for i in sorted(window):
            if i>=len(trace) or str(i*10**8) not in idx["frames"]:
                changes.append(dict(frame=i,missing=True))
                continue
            t=i*10**8
            now,after=trace[i-1:i+1]
            cmd=after['source_status']
            assert cmd['version']==i and cmd['stamp_ns']==now['stamp_ns']==after['nav_ack_ns']==t
            assert after['stamp_ns']==t+10**8
            entries=idx['frames'][str(t)]
            def unpack(topic,typ):
                meta=entries[topic]
                raw=z.read(meta['name'])
                assert sha256(raw).hexdigest()==meta['sha256']
                return deserialize_message(raw,typ)
            od=unpack('/scout/odom',Odometry)
            p=decode_grid(unpack('/scout/ht',GridMap))
            assert t==od.header.stamp.sec*10**9+od.header.stamp.nanosec==p['ns']
            assert dist(xytheta(od.pose.pose),now['odom_xyyaw'])<1.e-6
            cx,cy=(120+round(v/.04) for v in p['xy'][:2])
            samples=[]
            for x,y,k in [(32,353,6),(32,354,6),(32,355,6),(32,363,6),(32,364,6),(32,365,6)]:
                u,v=cx-x,cy-y
                if not 0<=u<241 or not 0<=v<241:
                    samples.append(dict(key=[x,y,k],outside_crop=True))
                    continue
                score=float(p['s'][k,u,v])
                entry=dict(key=[x,y,k],score=score if isfinite(score) else None)
                entry.update({key:bool(p[key][u,v]) for key in ('me','fresh','hard','ob','expired','v')})
                samples.append(entry)
            axis=lambda q:[q['x']+.1725*cos(q['yaw']), q['y']+.1725*sin(q['yaw']), q['z']+.84849]
            changes.append(dict(frame=i,ns=t,pose=now['odom_xyyaw'],axis_m=axis(now),next_axis_m=axis(after),cloud_sha=now['cloud_sha256'],
                ht=entries['/scout/ht'],odom=entries['/scout/odom'],reader_samples=samples,
                source=cmd.get('prefix_source'),proof=cmd.get('probe_proof'),status=cmd['status'],word=cmd['word'],ingress=cmd.get('ingress'),
                target=cmd.get('intermediate_target'),gate_margin=cmd.get('gate_margin'),swept_measured=cmd.get('swept_measured_cells'),
                swept_prior=cmd.get('swept_prior_cells'),result_frame=i+1,signed_m=after['signed_m'],turn_rad=after['turn_rad'],
                result_pose=after['odom_xyyaw'],result_cloud_sha=after['cloud_sha256']))
    runs[source.name]=dict(archive_sha256=idx['sha256'],rows=changes)
print(json.dumps(dict(fork=fork,scope='Direct HT and odometry wire samples. Reader samples are local measurements and do not identify the cause of replanning by themselves.',runs=runs),indent=2,allow_nan=False))
