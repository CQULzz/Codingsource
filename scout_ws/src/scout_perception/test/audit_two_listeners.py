"""Compare the real bag, GPU receipt, and both live listeners without repairing either log."""
from argparse import ArgumentParser
from collections import Counter, defaultdict
from hashlib import sha256
from itertools import islice
import json
from pathlib import Path

import numpy as np
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from rclpy.serialization import serialize_message

from scout_navigation.motion import geometry
from scout_perception.bag import frames,time_ns
from scout_perception.messages import grid,odom_tf
from scout_perception.upstream import MODEL, WEIGHT
from audit_real_ingress import raw_positions, EPS
from check_second_recording import ensure


def audit(folder):
    def read(name):
        return (folder/name).read_text().splitlines()

    main=defaultdict(list)
    for r in map(json.loads,read('replay.jsonl')):
        ensure('error' not in r,'main recorder reported error')
        main[r['topic']].append(r)
    info=[json.loads(l.split('[scout_perception]: ',1)[1]) for l in read('replay.log')
          if '[scout_perception]: {' in l]
    identity,=[r for r in info if 'weight_sha256' in r]
    bag,=[r['bag'] for r in info if 'bag' in r]
    pre=json.loads((folder/'preflight.json').read_text())
    ensure(bag==pre['selected'] and identity['device'] and identity['weight_sha256']==WEIGHT
           and identity['model_sha256']==MODEL and identity['terrain_profile']=='flat'
           and identity['variance_profile']=='t119','sensor or pipeline identity')
    gpu=[r for r in info if 'process_publish_ms' in r]
    ack=[r for r in info if 'ack_ns' in r]
    head,*listener=map(json.loads,read('capture.jsonl'))
    ns=[r['ns'] for r in gpu]
    ensure(sorted(set(ns))==ns and len(ns)==head['frames']==pre['prefix'] and head['ready']
           and [r['ack_ns'] for r in ack]==ns==[r['ns'] for r in listener],'GPU and independent clocks')
    for key in ('odom','points','path','global_path','elevation','untraversed'):
        ensure([r['stamp_ns'] for r in main[key]]==ns and all(r['frame']=='map' for r in main[key]),key)
    plans=[r['result'] for r in main['navigation_status']]
    ensure([r['stamp_ns'] for r in plans]==ns,'planner stamps')
    primary={r['stamp_ns']:r for r in main['ht']}
    ensure(len(primary)==len(main['ht']) and list(primary)==[t for t in ns if t in primary],'main HT order')
    hard_since={}
    conflicts=defaultdict(list)
    rows=[]
    for n,(packet,source,reply,entry,status) in enumerate(
            zip(islice(frames(bag),len(ns)),gpu,ack,listener,plans,strict=True),1):
        k=n-1
        t=ns[k]
        scan,base,lidar,_,span=packet
        ensure(n==reply['frame']==source['frame']==entry['frame']==status['version']
               and time_ns(scan)==t and span[0]<=t<=span[1] and span[1]-span[0]<=250000000
               and source['source']=='bag' and 0<=source['process_publish_ms']<=reply['process_to_ack_ms'],
               'counter, bracket or ACK')
        record=folder/'registered'/f'frame_{n:04}.npz'
        ensure(sha256(record.read_bytes()).hexdigest()==entry['npz_sha256'],'registered map')
        with np.load(record) as data:
            p={key:data[key] for key in data.files}
        hdr=Header(frame_id='map',stamp=Time(sec=t//10**9,nanosec=t%10**9))
        ht=grid(hdr,p)
        ensure(int(p['ns'])==t and sha256(serialize_message(ht)).hexdigest()==entry['grid_sha256'],
               f'GridMap CDR at {n}')
        odom_hash=sha256(serialize_message(odom_tf(hdr,base)[0])).hexdigest()
        od=main['odom'][k]
        err=float(np.max(abs(p['base']-base)))
        ensure(err<1e-9 and np.allclose(od['xyz'],base[:3,3],rtol=0,atol=1e-9)
               and np.allclose([*od['xyz'][:2],od['yaw']],p['root_m'],rtol=0,atol=1e-9)
               and np.allclose(status['measured_pose'][:3],p['root_m'],rtol=0,atol=1e-9),'pose')
        approved=p['me']&p['v']&~p['ob']
        ensure(np.array_equal(p['ph'],p['me']) and np.all(np.isfinite(p['s'])==approved[None])
               and not (p['hard']&~p['ob']).any(),'approval')
        counts={key:int(p[key].sum()) for key in ('me','ph','v','ob','hard','fresh')}
        counts['all_eight_valid']=int(approved.sum())
        counts['direction_varies']=int((np.ptp(p['s'][:,approved],axis=0)>1e-5).sum())
        ensure(entry['measured']==counts['me'] and entry['scored']==counts['all_eight_valid']
               and all(counts[a]==source[b] for a,b in [('all_eight_valid','scored'),('me','measured'),
                       ('ob','obstacles'),('hard','hard'),('fresh','fresh'),('direction_varies','varying')]),
               'GPU and independent counts')
        if t in primary:
            r=primary[t]
            ensure(r['frame']=='map' and r['resolution']==.04 and r['center']==[*p['xy'][:2],0.]
                   and r['layers']==list(ht.layers) and all(r[key]==val for key,val in counts.items()),
                   'main recorder disagrees')
        ensure(main['points'][k]['points']==source['points']
               and main['elevation'][k]['points']==np.isfinite(p['h']).sum()
               and status['prior_cells']==0 and main['path'][k]['poses']==status['path_poses']
               and bool(status['path_poses'])==status['ok']
               and main['untraversed'][k]['marked_cells']==status['untraversed_cells'],'cross-topic content')
        a=120+np.rint(p['xy'][:2]/.04).astype(int)
        for q in (a-np.argwhere(p['hard'])).tolist():
            hard_since.setdefault(tuple(q),n)
        body=geometry((0.,0.),tuple(status['measured_pose']),(0.,0.))[0]
        overlap=body&hard_since.keys()
        current=0
        for q in sorted(overlap):
            i,j=a-q
            fresh=bool(p['hard'][i,j])
            current+=fresh
            conflicts[q].append(dict(frame=n,wire_hard=fresh,wire_ob=bool(p['ob'][i,j]),
                                     wire_me=bool(p['me'][i,j])))
        rows.append(dict(frame=n,ns=t,main_ht=t in primary,independent_ht_sha256=entry['grid_sha256'],
                         odom_cdr_reconstructed_same=odom_hash==entry['odom_sha256'],base_max_abs=err,
                         counts=counts,body_hard_current=current,body_hard_latched_only=len(overlap)-current,
                         gpu_publish_ms=source['process_publish_ms'],ack_ms=reply['process_to_ack_ms']))
    # A hard veto in the *real* profile is a local step in the filtered map.
    # Record the actual incoming beams at its first occurrence, even if zero.
    first_hits=[]
    for n,(scan,base,lidar,_,_) in enumerate(islice(frames(bag),len(ns)),1):
        cells=[q for q in sorted(conflicts) if hard_since[q]==n]
        if not cells:
            continue
        _,body,hits,_,_,self_mask=raw_positions(scan,dict(base=base,lidar=lidar))
        with np.load(folder/'registered'/f'frame_{n:04}.npz') as reg:
            a=120+np.rint(reg['xy'][:2]/.04).astype(int)
            for q in cells:
                i,j=a-q
                selected=(abs(hits[:,:2]-.04*np.asarray(q))<=.02+EPS).all(axis=1)
                use=selected&~self_mask
                first_hits.append(dict(cell=q,first_hard=n,body_overlap=conflicts[q],height=float(reg['h'][i,j]),
                                     raw_candidates=int(selected.sum()),self_filtered=int((selected&self_mask).sum()),
                                     possible_body_z_m=body[use,2].tolist(),possible_world_z_m=hits[use,2].tolist()))
    return dict(source=bag,device=identity,counts={k:len(v) for k,v in main.items()},
                primary_ht_complete=len(primary)==len(ns),
                missing_primary_ht_frames=[r['frame'] for r in rows if not r['main_ht']],
                independent_grid_cdr_equal=len(rows),matched_primary_ht_summaries=len(primary),
                gpu_frames=len(ns),planner_acks=len(ack),max_abs_pose_matrix_error=max(r['base_max_abs'] for r in rows),
                reconstructed_odom_cdr_equal=sum(r['odom_cdr_reconstructed_same'] for r in rows),
                scope='Odometry compared as poses. No original odometry CDR retained. Main recorder not repaired.',
                hard_body_frames=dict(Counter('both' if a and b else 'current' if a else 'latched_only' if b else 'none'
                           for a,b in ((r['body_hard_current'],r['body_hard_latched_only']) for r in rows))),
                hard_body_cells=len(conflicts),first_hits=first_hits,rows=rows)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    print(json.dumps(audit(parser.parse_args().folder),indent=2,allow_nan=False))
