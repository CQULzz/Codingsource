"""Recorded HT evidence on a physical segment and its opposed traversal. No simulation or controller."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from math import pi,dist,atan2, degrees
from pathlib import Path
from zipfile import ZipFile
import gzip
import json
import numpy as np
from scipy.ndimage import minimum_filter,distance_transform_edt
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from scout_navigation.messages import decode_grid
from scout_navigation.motion import centre,geometry,template,angle
from scout_navigation import lattice as T
from scout_navigation import storage
from audit_sweeps import PRIOR,require,motion,TICK

GARAGE=Path('evidence/garage')
SIM=Path('evidence/sim')


def ordered(f):
    return list(map(json.loads,f.read_text().splitlines()))


def decode(blob,h,n):
    require(sha256(blob).hexdigest()==h,'grid checksum')
    message=deserialize_message(blob,GridMap)
    p=decode_grid(message)
    arrays=dict(zip(message.layers,message.data))
    for key in ('plane_valid','slope_y'):
        if key not in arrays:
            continue
        require(arrays[key].layout==arrays['h'].layout,'misaligned plane')
        arr=np.asarray(arrays[key].data,dtype=np.float32).reshape(241,241).T
        if key=='plane_valid':
            require(((arr==0)|(arr==1)).all(),'nonbinary plane')
            arr=arr.astype(bool)
        p[key]=arr
    require(p['ns']==n*TICK and message.header.frame_id=='map','map time')
    return p,120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)


def margin(plane,keys,o,p):
    out=[]
    for x,y,k,z in sorted(keys):
        i,j=o-[x,y]
        require(0<=i<241 and 0<=j<241 and z==50,'read geometry')
        score=float(p['s'][k,i,j])
        require(p['me'][i,j] and p['v'][i,j] and not p['ob'][i,j] and
                not p['expired'][i,j] and np.isfinite(score),'missing evidence')
        w=np.s_[i-25:i+26,j-25:j+26]
        require(p['me'][w].size==2601,'unseen context')
        out.append(dict(gate=[x,y,k,z],center_cell=centre((x,y,k,z)),xy_m=[x*.04,y*.04],score=score,
            opposite_head_at_same_gate=float(p['s'][(k+4)%8,i,j]),
            nearest_blocked_m=float(plane[i,j]),window_hard=int(p['hard'][w].sum()),
            window_ob=int(p['ob'][w].sum()),window_expired=int(p['expired'][w].sum()),
            window_unmeasured=int((~p['me'][w]).sum())))
    return out


def indoor(run,n0):
    root=SIM/('indoor_door_'+run)
    meta=json.loads((root/'rejection_cdr.json').read_text())
    history=json.loads((root/'history.json').read_text())
    for name in ('trajectory.jsonl','receipts.jsonl','rejection_cdr.zip','rejection_cdr.json'):
        require(sha256((root/name).read_bytes()).hexdigest()==history['sha256'][name],'archive changed')
    poses=ordered(root/'trajectory.jsonl')
    receipts=ordered(root/'receipts.jsonl')
    plans={}
    for n in (n0,n0+1):
        a,b=poses[n-1:n+1]
        require(a['stamp_ns']==b['source_plan_ns']==b['nav_ack_ns']==n*TICK and
            b['source_status']==receipts[n-1]['result'] and b['signed_m']<0 and not b['turn_rad'],'receipt')
        yaw=a['yaw']
        d=-b['signed_m']
        sweep,actual=motion(a,b)
        actions=[(a,angle(yaw+pi),d),(b,yaw,d),(a,yaw,-d),(b,angle(yaw+pi),-d)]
        gates=[]
        for t,theta,sign in actions:
            body,keys=geometry((0.,0.),(t['x'],t['y'],theta,0),(sign,0.))
            require(sweep==body,'footprint differs between directions')
            gates.append(keys)
        require(actual==gates[1]==gates[2] and gates[0]==gates[3] and
                {centre(k) for k in actual}=={centre(k) for k in gates[0]},'centers differ')
        require(not sweep&PRIOR,'sweep touches prior')
        plans[n]=sweep,gates[:2],actions
    keys=set().union(*(k for _,g,_ in plans.values() for k in g))
    prior_low={}
    tiles={}
    events=[]
    with ZipFile(root/'rejection_cdr.zip') as archive:
        for n in range(1,n0+2):
            entry=meta['frames'][str(n*TICK)]['/scout/ht']
            p,o=decode(archive.read(entry['name']),entry['sha256'],n)
            storage.update(tiles,*map(int,o),p['me'],p['ob'],p['hard'],p['fresh'],p['me']&p['v']&~p['ob'],p['s'])
            if n in plans:
                body,gates,actions=plans[n]
                ij=tuple((o-np.asarray(list(body))).T)
                bounds={k:int(p[k][ij].sum()) for k in ('me','ob','hard','expired')}
                require(bounds==dict(me=len(body),ob=0,hard=0,expired=0),'current support')
                direct=storage.Cells(tiles,'direct')
                require(all(c in direct for c in body),'latched obstacle')
                plane=distance_transform_edt(~p['ob'])*.04
                reads=[margin(plane,k,o,p) for k in gates]
                for group in reads:
                    for r in group:
                        r['earlier_low']=prior_low.get(tuple(r['gate']))
                t,u=poses[n-1:n+1]
                events.append(dict(frame=n,ns=n*TICK,cdr=entry['name'],sha256=entry['sha256'],
                    positions=[[v['x'],v['y'],v['z']] for v in (t,u)],
                    observed_yaw=t['yaw'],A_to_B_forward_yaw=actions[0][1],B_to_A_forward_yaw=actions[1][1],
                    distance_m=actions[0][2],identical_sweep_count=len(body),verified_support=bounds,
                    prior_overlap=0,latched_veto_in_sweep=0,
                    actual_action='A to B reverse with the B to A forward heading and identical gates',
                    A_to_B_forward=reads[0],B_to_A_forward=reads[1],
                    min_scores=[min(r['score'] for r in a) for a in reads],
                    span_raw_height_m=[float(p['h'][ij].min()),float(p['h'][ij].max())]))
            for x,y,k,z in keys:
                i,j=o-[x,y]
                if 0<=i<241 and 0<=j<241 and p['me'][i,j] and p['v'][i,j] and p['s'][k,i,j]<.5:
                    prior_low.setdefault((x,y,k,z),dict(first=n,score=float(p['s'][k,i,j])))
    return dict(run=run,zip=str(root/'rejection_cdr.zip'),archive_sha256=history['sha256']['rejection_cdr.zip'],
        trajectory_sha256=history['sha256']['trajectory.jsonl'],map_to_world_xy_m=[0.,0.],events=events)


def garage_record(root,n,extra=None):
    indexed=ordered(root/'navigation.jsonl')
    rec,=[r for r in indexed if r['topic']=='ht' and r['stamp_ns']==n*TICK]
    poses=ordered(root/'trajectory.jsonl')
    t=poses[n-1]
    offset=np.array([t['x']-t['map_x'],t['y']-t['map_y']])
    require(all(dist((r['x']-r['map_x'],r['y']-r['map_y']),offset)<1e-7 for r in poses),'map shift')
    require(np.allclose(offset,[40.,39.]) or np.allclose(offset,[40.,49.]),'unexpected trajectory')
    if extra:
        f=extra/f'v{n}_ht_01.cdr.gz'
        meta,=[r for r in ordered(extra/'records.jsonl') if r['file']==f.name]
        require(meta['cdr_sha256']==rec['ht_sha256'] and
            sha256(f.read_bytes()).hexdigest()==meta['gzip_sha256'],'independent CDR')
    else:
        f=root/f'ht_{n*TICK}.cdr.gz'
    p,o=decode(gzip.decompress(f.read_bytes()),rec['ht_sha256'],n)
    down,k1,_=template(4,'F')
    up,k2,_=template(12,'F')
    footprint={(x,y) for x in range(-9,10) for y in range(-12,14)}
    require(set(down)==footprint=={(x,y+1) for x,y in up} and
            set(k1)=={(0,12,2,50),(0,13,2,50)} and {(x,y+1,k,z) for x,y,k,z in k2}==
            {(0,-12,6,50),(0,-11,6,50)},'template')
    support=p['me']&~p['ob']&~p['hard']&~p['expired']
    valid=minimum_filter(support.astype('u1'),size=(19,26),mode='constant',cval=0).astype(bool)
    slope=p['plane_valid']&(p['slope_y']<=-np.tan(np.deg2rad(2)))
    valid &= slope & np.roll(slope,1,axis=1)
    current=valid.copy()
    for k,offsets in ((2,(12,13)),(6,(-11,-12))):
        for d in offsets:
            current &= np.roll(support&p['v']&np.isfinite(p['s'][k]),d,axis=1)
    index=np.indices(current.shape)
    xx,yy=o[0]-index[0],o[1]-index[1]
    prior=(2*abs(xx)+1)**2+(2*abs(yy)+1)**2<=150**2
    outside=minimum_filter((~prior).astype('u1'),size=(19,26),mode='constant',cval=0).astype(bool)
    u=np.minimum(np.roll(p['s'][2],12,axis=1),np.roll(p['s'][2],13,axis=1))
    v=np.minimum(np.roll(p['s'][6],-11,axis=1),np.roll(p['s'][6],-12,axis=1))
    different=current&((u>=.50)!=(v>=.50))
    y_world=yy+int(round(offset[1]/.04))
    on_track=(xx==0)&(y_world>=1068)&(y_world<1132)
    track=[]
    for y in range(1068,1132):
        ij=(o[0],o[1]-(y-int(round(offset[1]/.04))))
        if 0<=ij[1]<241 and current[ij]:
            track.append(dict(y0_grid=y,down=float(u[ij]),up=float(v[ij]),outside_prior=bool(outside[ij])))
    examples=[]
    for i,j in zip(*np.where(different)):
        x,y=map(int,o-[i,j])
        front=[]
        for k,steps in ((2,(12,13)),(6,(-11,-12))):
            front.append([dict(cell=[x,y+d],score=float(p['s'][k,i,j-d]),
                swap_channel_only=float(p['s'][(k+4)%8,i,j-d])) for d in steps])
        examples.append(dict(grid=[x,y],world_xy_m=(offset+.04*np.array([x,y])).tolist(),
            outside=bool(outside[i,j]),axis=x==0,down=float(u[i,j]),up=float(v[i,j]),fronts=front))
    return dict(file=str(f),sha256=rec['ht_sha256'],ns=n*TICK,frame=n,map_to_world_xy_m=offset.tolist(),
        current_cells=int(current.sum()),asymmetric=int(different.sum()),
        entire_sweep_outside_disk=int((current&outside).sum()),
        different_outside_disk=int((different&outside).sum()),axis_different=int((different&(xx==0)).sum()),
        preregistered_axis=dict(pairs=int(on_track.sum()),both_scored=int((on_track&current).sum()),
            separated=int((on_track&different).sum()),rows=track),examples=examples)


def garage():
    results=[]
    for root in (GARAGE/'main_down_01/run',GARAGE/'main_entry_20261219_011246'):
        for n in (17,18):
            results.append(garage_record(root,n))
    for direction in ('up','down'):
        root=GARAGE/f'grade10_{direction}_ingress_01'
        for n in (144,145,146):
            results.append(garage_record(root,n))
        for n in range(167,174):
            results.append(garage_record(root,n,GARAGE/'ingress_protocol_01'/f'{direction}_capture'))
    return results


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('scene',choices=['indoor','garage'])
    args=parser.parse_args()
    rows=garage() if args.scene=='garage' else [indoor('detour02',893),indoor('probe01',897)]
    print(json.dumps(dict(scene=args.scene,rows=rows),allow_nan=False,separators=(',',':')))
