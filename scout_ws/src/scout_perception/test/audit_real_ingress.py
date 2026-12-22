"""Post-hoc audit of registered GPU observations. Never modifies support or poses."""
from collections import Counter
from contextlib import closing
from hashlib import sha256
import json
from math import pi
from pathlib import Path
import sqlite3

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from scout_perception.bag import xyz,time_ns
from scout_perception.runtime import BAG
from scout_navigation.engine import quantize, ingress, check_motion, short_turns
from scout_navigation.terrain import Mission, world
from scout_navigation.motion import geometry, direct, advance, name

OUT=Path('evidence/perception')
EPS=.00002


def require(ok,label):
    if not ok:
        raise ValueError(label)


def scans():
    """Read the first 64 sensor payloads. Use the saved transform from each same-stamp frame."""
    db,=BAG.glob('*.db3')
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as conn:
        sql="""SELECT messages.data FROM messages JOIN topics ON topics.id=topic_id
               WHERE topics.name='/rslidar_points' ORDER BY messages.timestamp,messages.id LIMIT 64"""
        for data, in conn.execute(sql):
            yield deserialize_message(data,PointCloud2)


def attempts(layer,pose):
    i,j,h=quantize(pose[:3])
    options=[]
    for dx in range(-3,4):
        for dy in range(-3,4):
            target=(i+dx,j+dy,h)
            for commands in direct(pose,(*world(target),None)):
                cost=sum(abs(ds)+abs(w)*2/pi for ds,w in commands)
                options.append((cost,target,tuple(short_turns(commands))))
    rows=[]
    for rank,(_,target,commands) in enumerate(sorted(options)[:10],1):
        row=dict(rank=rank,target=target,word=''.join(map(name,commands)))
        reason=layer.check(target,'S')
        if reason[0]=='ok':
            p=pose
            for index,cmd in enumerate(commands):
                reason=check_motion(layer,p,cmd)
                if reason[0]!='ok':
                    row['failed_index']=index
                    break
                p=advance(p,cmd)
        row['result']=reason
        rows.append(row)
    return rows


def raw_positions(msg,p):
    # Geometry for an independent endpoint count only. A return never creates
    # a measured cell in this audit. Use a band around all integer boundaries.
    cloud=xyz(msg)
    cloud=cloud[np.isfinite(cloud).all(axis=1)].astype(float)
    relative=np.linalg.inv(p['base'])@p['lidar']
    body=cloud@relative[:3,:3].T+relative[:3,3]
    self_mask=((abs(body[:,0])<.52)&(abs(body[:,1])<.41)&(body[:,2]>-.08)&(body[:,2]<1.05))
    hits=cloud@p['lidar'][:3,:3].T+p['lidar'][:3,3]
    xy=hits[:,:2]
    cells=np.floor(xy*25.+.5).astype(int)
    gap=.02-np.abs(xy-.04*cells)
    return cloud,body,hits,cells,gap,self_mask


def probe(q,frame,p,observations,history,pose):
    x,y=q
    i,j=120+np.rint(p['xy'][:2]/.04).astype(int)-q
    h=float(p['h'][i,j])
    near=p['me'][i-1:i+2,j-1:j+2]
    heights=p['h'][i-1:i+2,j-1:j+2][near]
    diff=np.abs(heights-h)
    stable_neighbour=bool((diff<.12).any())
    last=history[q]
    prev=last['frame']
    raw=observations[prev-1]
    # Conservatively include potential FP32 boundary ties for the noise bound.
    selected=(np.abs(raw[0]-.04*np.asarray(q))<=.02+EPS).all(axis=1)
    require(selected.any(),f'no candidate beam at last measured return {q}, {prev}')
    rmax=float(.05*np.max(raw[1][selected]**2))
    # At the fresh observation, the fused variance vR/(v+R) cannot exceed
    # R. The visibility pass skips fresh cells (zero age). Each later time
    # update contributes at most .01, since the validity factor is <=1.
    bound=rmax+.01*(frame-prev)
    later_hits=[]
    for stamp,(xy,z) in enumerate(observations[prev:frame],prev+1):
        count=int((np.abs(xy-.04*np.asarray(q))<=.02+EPS).all(axis=1).sum())
        if count:
            later_hits.append([stamp,count])
    return dict(cell=q,h=h,last_fresh=prev,last_fresh_h=last['h'],age_ticks=frame-prev,
        age_s=(int(p['ns'])-last['ns'])/1.e9,
        h_change_m=h-last['h'],near_measured=len(diff),min_neighbour_difference_m=float(diff.min()) if len(diff) else None,
        has_close_measured_neighbour=stable_neighbour,last_noise_upper=rmax,
        variance_upper_time_only=bound,nonage_increase_required=bool(stable_neighbour and bound<.25-1.e-5),
        possible_returns_since_fresh=later_hits,relative_to_footprint_m=h-float(p['base'][2,3]))


def audit():
    versions=[r for s in Path('evidence/navigation/profiles64_v1.jsonl').read_text().splitlines()
              if (r:=json.loads(s))['kind']=='page' and r['stream']=='auto']
    metadata=list(map(json.loads,(OUT/'registered.jsonl').read_text().splitlines()))[1:]
    require(len(versions)==len(metadata)==64,'expected registered 64-frame evidence')
    seen_kept=set()
    seen_self=set()
    possible_kept=set()
    observations=[]
    history={}
    m=None
    totals=Counter()
    categories=Counter()
    rows=[]
    for n,(msg,record,nav) in enumerate(zip(scans(),metadata,versions,strict=True),1):
        path=OUT/'registered'/f'frame_{n:04}.npz'
        require(nav['sha256']==sha256(path.read_bytes()).hexdigest(),'registered NPZ changed')
        with np.load(path) as f:
            p={k:f[k] for k in f.files}
        ns=int(p['ns'])
        require(time_ns(msg)==ns==record['ns']==nav['stamp_ns'] and n==nav['version'],'sensor clock')
        require(msg.header.frame_id=='rslidar' and
                np.array_equal(p['base'][:2,3],p['root_m'][:2]),'measurement pose')
        pose=(*p['root_m'],0)
        address=(*quantize(pose[:3]),0)
        if m is None:
            m=Mission('ingress_audit',address,sim_prior=False,start_xy=pose[:2])
        m.ingest_ht(p,task=m.task,parent=m.version,root=address)
        require(not m.prior and not m.low,'unexpected prior or low latch')
        origin=120+np.rint(p['xy'][:2]/.04).astype(int)
        cloud,local,hits,cells,gap,filtered=raw_positions(msg,p)
        require(int((~filtered).sum())==record['points'],'body filtering count')
        # Limit the endpoint history to the local registered map plus the
        # quantisation band. This is just an index, never a source of support.
        crop=(np.abs(cells-(origin-120))<=121).all(axis=1)
        active=crop & ~filtered
        observations.append((hits[active,:2],cloud[active,2]))
        retained=set(map(tuple,np.unique(cells[active],axis=0).tolist()))
        seen_kept.update(retained)
        seen_self.update(map(tuple,np.unique(cells[crop&filtered],axis=0).tolist()))
        uncertain=active & (gap<=EPS).any(axis=1)
        for q,xy,g in zip(cells[uncertain],hits[uncertain,:2],gap[uncertain]):
            for dx in ([0,int(np.sign(xy[0]-.04*q[0]))] if g[0]<=EPS else [0]):
                for dy in ([0,int(np.sign(xy[1]-.04*q[1]))] if g[1]<=EPS else [0]):
                    possible_kept.add(tuple(map(int,q+[dx,dy])))
        for i,j in zip(*np.where(p['fresh'])):
            q=(int(origin[0]-i),int(origin[1]-j))
            history[q]=dict(frame=n,ns=ns,h=float(p['h'][i,j]))
        body,stop_gates=geometry((0.,0.),pose,(0.,0.))
        missing=body-m.direct
        require(not stop_gates,'stationary gate semantics changed')
        stop=check_motion(m.layer,pose,(0.,0.))
        bridge,why=ingress(m.layer,pose)
        prod=nav['results']['baseline']
        require((bridge is None)==(prod['status']=='unsafe_ingress'),'ingress state differs')
        if bridge is None:
            require(json.loads(json.dumps(why))==prod['why'],'first refusal differs')
        unknown=[]
        quality=[]
        counts=Counter()
        for q in sorted(missing):
            i,j=origin-q
            if q in m.hard:
                counts['hard']+=1
            elif p['ob'][i,j]:
                counts['quality']+=1
                quality.append(probe(q,n,p,observations,history,pose))
            elif q in m.veto:
                counts['latched_veto']+=1
            elif q in m.measured_seen:
                counts['lost_support']+=1
            else:
                unknown.append(q)
                counts['never_measured']+=1
                group=('retained_ray_no_support' if q in seen_kept else
                       'near_retained_boundary' if q in possible_kept else
                       'only_body_filtered_hits' if q in seen_self else 'no_endpoint')
                counts[group]+=1
        for k in ('hard','quality','latched_veto','lost_support','never_measured',
                  'retained_ray_no_support','near_retained_boundary','only_body_filtered_hits','no_endpoint'):
            counts[k]+=0
        require(sum(counts[k] for k in ('hard','quality','latched_veto','lost_support','never_measured'))==len(missing),
                'support partitions')
        if unknown:
            category='unknown_and_quality' if quality else 'unknown_only'
        elif quality:
            category='quality_only'
        elif missing:
            category='other_support'
        elif not bridge:
            category='connector'
        else:
            category='accepted'
        categories[category]+=1
        totals.update(counts)
        item=dict(frame=n,ns=ns,pose=pose[:3],body_cells=len(body),measured_stop_cells=len(body)-len(missing),
                  category=category,status=prod['status'],stop=stop,ingress_failure=why,
                  raw_sha256=sha256(msg.data).hexdigest(),retained_points=int((~filtered).sum()),
                  filtered_points=int(filtered.sum()),filtered_local_height_range_m=[float(local[filtered,2].min()),float(local[filtered,2].max())],
                  retained_raw_world_hits_in_footprint=len(retained&body),support_counts=dict(counts),
                  quality_cells=quality)
        if category=='connector':
            item['candidates']=attempts(m.layer,pose)
        rows.append(item)
    return dict(scope='Raw matched endpoints and archived GPU products, no map update or planner command. Quality flags are not physical obstacle labels. Time-only variance upper bound assumes no post-observation outlier or visibility increments.',
                frames=len(rows),categories=dict(categories),totals=dict(totals),
                endpoint_boundary_band_m=EPS,recording=str(BAG),rows=rows)


if __name__=='__main__':
    print(json.dumps(audit(),indent=2,allow_nan=False))
