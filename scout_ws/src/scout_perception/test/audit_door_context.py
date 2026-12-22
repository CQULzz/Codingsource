"""Post-hoc support counts on recorded HT maps. No mapper, scores, or robot commands."""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.ndimage import distance_transform_edt
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_perception.upstream import BRIDGE, PINS

DEPTH=31  # 25-cell half window + 6-cell reach of the 0.25 m nearest neighbour
TICK=100000000
GOAL=(29,409)
NOSE=(29,421)
COLUMNS=np.array([(x,y) for x in range(26,34) for y in range(369,422)])
REVERSE=[(31,357),(31,358)]+[(32,y) for y in range(357,366)]


def require(ok,detail):
    if not ok:
        raise ValueError(detail)


def file_hash(p):
    h=sha256()
    with p.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):
            h.update(chunk)
    return h.hexdigest()


def support_counts(mask):
    # Only trust windows with all required neighbours inside the published crop.
    a=np.pad(mask.astype(np.int32),((1,0),(1,0))).cumsum(0).cumsum(1)
    return (a[51:,51:]+a[:-51,:-51]-a[51:,:-51]-a[:-51,51:])[6:-6,6:-6]


def masks(p):
    finite=np.isfinite(p['h'])
    source=p['me'] | (p['ob'] & finite)
    # In the fixed-height flat profile only expired finite rejects lack a
    # finite obstacle height. Raw hard hits can have NaN h without rejection.
    require(np.array_equal(finite & ~source,p['expired']),'unclassified finite height')
    require(np.array_equal(p['me'],p['ph']) and not np.any(p['ob']&p['me']),'support mask')
    approved=p['me'] & p['v']
    require(np.array_equal(np.isfinite(p['s']),np.broadcast_to(approved,p['s'].shape)),
            'wrong score transport')
    return source,approved


def snapshot(p,pose,entry):
    source,approved=masks(p)
    a=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
    near=distance_transform_edt(~source)*.04<=.25
    far=support_counts(~near)
    expired=support_counts(p['expired'])
    truth=p['v'][DEPTH:-DEPTH,DEPTH:-DEPTH]
    require(np.array_equal((far<=260)&(expired==0),truth),'support geometry != wire v')
    distance,nearest=distance_transform_edt(~approved,return_indices=True)
    x,y=np.indices(near.shape)
    x,y=a[0]-x,a[1]-y

    def sample(q,heading=2):
        i,j=a-q
        require(min(i,j,240-i,240-j)>=DEPTH,'unpublished halo required')
        w=(abs(x-q[0])<=25)&(abs(y-q[1])<=25)
        gap=w&~near
        neg_x=int((gap&(x<17)).sum())
        pos_x=int((gap&(x>42)).sum())
        mid=int((gap&(x>=17)&(x<=42)).sum())
        by_y=[int((gap&group).sum()) for group in (y<370,(y>=370)&(y<395),
                                                  (y>=395)&(y<422),y>=422)]
        veto_h=p['h'][w&source&p['ob']]
        ground_h=p['h'][w&p['me']]
        def span(h):
            return [float(h.min()),float(h.max())] if len(h) else None
        u,v=(a-nearest[:,i,j]).tolist()
        sub=(slice(i-1,i+2),slice(j-1,j+2))
        return dict(cell=list(map(int,q)),measured=bool(p['me'][i,j]),fresh=bool(p['fresh'][i,j]),
                    obstacle=bool(p['ob'][i,j]),valid=bool(p['v'][i,j]),
                    height=float(p['h'][i,j]) if np.isfinite(p['h'][i,j]) else None,
                    channel=heading,score=float(p['s'][heading,i,j]) if approved[i,j] else None,
                    measured_3x3=int(p['me'][sub].sum()),fresh_3x3=int(p['fresh'][sub].sum()),
                    window_measured=len(ground_h),window_finite_obstacle=len(veto_h),
                    window_measured_h=span(ground_h),window_finite_obstacle_h=span(veto_h),
                    window_raw_hard_without_h=int((~source&p['hard']&w).sum()),
                    window_expired=int(expired[i-DEPTH,j-DEPTH]),far=int(gap.sum()),
                    deficit=max(0,int(gap.sum())-260),far_by_x=[neg_x,mid,pos_x],far_by_y=by_y,
                    near_scored_cell=[u,v],near_scored_m=float(distance[i,j]*.04))

    rows=[sample(q) for q in COLUMNS]
    reverse=[sample(q,6) for q in REVERSE]
    # Each of the 52 one-cell translations per column tests two distinct
    # endpoints. Consecutive translations share one of those endpoints.
    pairs=np.isfinite([np.nan if r['score'] is None else r['score'] for r in rows]).reshape(8,53)
    def region(xx,yy):
        u,v=a-[xx,yy]
        return dict(cell=[xx,yy],measured=bool(p['me'][u,v]),fresh=bool(p['fresh'][u,v]),
                    hard=bool(p['hard'][u,v]),obstacle=bool(p['ob'][u,v]),near=bool(near[u,v]),
                    h=float(p['h'][u,v]) if np.isfinite(p['h'][u,v]) else None)
    return dict(frame=p['ns']//TICK,pose=pose,ht_sha256=entry['sha256'],
                map_centre=p['xy'],support_checked=int(truth.size),support_mismatches=0,
                expired_map=int(p['expired'].sum()),goal=sample(GOAL),front=sample(NOSE),
                crossing_cells=len(rows),measured=sum(z['measured'] for z in rows),
                fresh=sum(z['fresh'] for z in rows),obstacle=sum(z['obstacle'] for z in rows),
                valid=sum(z['valid'] for z in rows),s2_finite=int(pairs.sum()),
                endpoints_invalid_both=int((~pairs[:,1:]&~pairs[:,:-1]).sum()),
                crossing_expired_windows=sum(z['window_expired']>0 for z in rows),
                min_max_far=[min(z['far'] for z in rows),max(z['far'] for z in rows)],
                min_max_near_scored_m=[min(z['near_scored_m'] for z in rows),
                                       max(z['near_scored_m'] for z in rows)],
                profiles=[region(xx,yy) for yy in [369,380,390,400,409,421] for xx in range(4,55)],
                rows=rows,reverse=reverse)


def audit(folder,index):
    manifest=json.loads((folder/'rejection_cdr.json').read_text())
    archive=folder/'rejection_cdr.zip'
    require(file_hash(archive)==manifest['sha256'],'archive')
    sources=json.loads((folder/'sources.json').read_text())
    for name in ('gpu','messages','upstream'):
        path=Path(f'src/scout_perception/scout_perception/{name}.py')
        require(file_hash(path)==sources[str(path)],'pipeline source drift')
    cmd=json.loads((folder/'cmd.json').read_text())
    require('terrain_profile:=flat' in cmd and 'variance_profile:=cmu' in cmd,'wrong terrain')
    trajectory=[json.loads(r) for r in (folder/'trajectory.jsonl').read_text().splitlines()]
    hist=np.zeros((len(COLUMNS),5),int)
    supported=[]
    reverse_history=[]
    record=None
    with ZipFile(archive) as f:
        for n in range(1,manifest['count']+1):
            ns=n*TICK
            entries=manifest['frames'][str(ns)]
            def read(topic,cls):
                e=entries['/scout/'+topic]
                b=f.read(e['name'])
                require(len(b)==e['bytes'] and sha256(b).hexdigest()==e['sha256'],'CDR hash')
                m=deserialize_message(b,cls)
                require(m.header.frame_id=='map' and stamp_ns(m.header)==ns,'frame and timestamp')
                return m
            pose=xytheta(read('odom',Odometry).pose.pose)
            t=trajectory[n-1]
            require(t['stamp_ns']==ns and np.allclose(pose,t['odom_xyyaw'],atol=1e-8,rtol=0.),'pose')
            if max(abs(pose[0]-1.18),abs(pose[1]-15.8))>6.1:
                continue  # published 4.80 m radius plus 1.04 m half strip and 0.02 m rounding
            p=decode_grid(read('ht',GridMap))
            a=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
            require(np.max(np.abs(np.asarray(p['xy'][:2])-pose[:2]))<=.02001,'registration')
            i,j=(a-COLUMNS).T
            good=(i>=0)&(i<=240)&(j>=0)&(j<=240)
            if not good.any():
                continue
            _,approved=masks(p)
            u,v=i[good],j[good]
            m=p['me'][u,v]
            h=p['fresh'][u,v]
            ok=approved[u,v]
            passed=p['s'][2,u,v]>=.5
            hist[good]+=np.column_stack((np.ones(len(u),int),m,h,ok,passed))
            ri,rj=(a-REVERSE).T
            if (min(ri.min(),rj.min())>=0 and max(ri.max(),rj.max())<=240):
                reverse_history.append(dict(frame=n,
                    channel6=[float(r) if np.isfinite(r) else None for r in p['s'][6,ri,rj]],
                    fresh=p['fresh'][ri,rj].tolist()))
            if n==index:
                record=snapshot(p,pose,entries['/scout/ht'])
                record['cloud_payload_sha256']=t['cloud_sha256']
                record['strictly_earlier_or_same_ever_scored']=int((hist[:,3]>0).sum())
            supported.append(dict(frame=n,in_crop=len(u),measured=int(m.sum()),fresh=int(h.sum()),
                                  scored=int(ok.sum()),pass_s2=int(passed.sum()),pose=pose))
    require(record is not None,'missing snapshot')
    return dict(run=folder.name,archive_sha256=manifest['sha256'],frames=manifest['count'],
                source_checked=['gpu.py','messages.py','upstream.py'],
                context_source_sha256=PINS[BRIDGE+'cuda_ht_context.py'],
                geometry='Grid is in 0.04 m. Windows are 51x51 with 0.25 m nearest radius. At most 260 far, no expiry.',
                far_by_x='x<17, 17<=x<=42, x>42. Recorded entrance width projected along the full y axis.',
                far_by_y='y<370, 370..394, 395..421, y>=422. All limits in 4 cm world cells.',
                positive_y='8 forward columns x=26..33. Each checks 52 moves y=357..408 to y+1. '
                           'The two s2 front gates at y+12 and y+13 give 424 distinct cells.',
                entry_plane='Separate navigation crossing_audit.py enumerates 472 lattice F/R translations '
                            'crossing the entry y=14.79743 m within the full aperture, including oblique motion. '
                            'Count includes a stop check. It is not the count of distinct front cells.',
                reverse_order=REVERSE,reverse_history=reverse_history,
                scope='Read-only analysis of published maps. No raw cloud payload, replacement scores or motion.',
                snapshot=record,in_crop_frames=len(supported),ever_scored=int((hist[:,3]>0).sum()),
                ever_pass_s2=int((hist[:,4]>0).sum()),ever_fresh=int((hist[:,2]>0).sum()),
                max_scored_one_frame=max(s['scored'] for s in supported),
                history_columns=['x','y','in_crop','measured','fresh','scored','pass_s2'],
                history=np.column_stack((COLUMNS,hist)).tolist(),frames_in_crop=supported)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    parser.add_argument('--frame',type=int,default=719)
    args=parser.parse_args()
    print(json.dumps(audit(args.directory,args.frame),allow_nan=False,indent=2))
