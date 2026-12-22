"""Paired fixed-input sensitivity audit, never sends ROS messages or commands."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import numpy as np
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from .runtime import RAW, WEIGHTS
from .bag import time_ns, xyz, matrix
from .messages import origins
from .gpu import Pipeline


def synchronized(db):
    conn = sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    incoming = {}
    last_ns = 0
    try:
        names = {row[0] for row in conn.execute("SELECT name FROM topics")}
        if not {'/scout/odom', '/scout/ht', '/scout/points'} <= names:
            raise ValueError('GPU comparison requires recorded odom, HT and raw points')

        sql = """SELECT topics.name,messages.data FROM messages
                 JOIN topics ON messages.topic_id=topics.id
                 WHERE topics.name IN ('/scout/odom','/scout/ht','/scout/points')
                 ORDER BY messages.timestamp,messages.id"""
        for name,data in conn.execute(sql):
            key = name.split('/')[-1]
            msg = deserialize_message(data,{'odom':Odometry,'points':PointCloud2,'ht':GridMap}[key])
            ns = time_ns(msg)
            batch = incoming.setdefault(ns,{})
            if ns <= last_ns or key in batch:
                raise ValueError(f'Duplicate or out-of-order {key} at {ns}')
            batch[key] = msg
            if len(batch)==3:
                if ns != last_ns+100000000:
                    raise ValueError(f'Missing simulation tick before {ns}')
                last_ns = ns
                yield ns,incoming.pop(ns)
        if not last_ns or (incoming and
                (len(incoming) != 1 or set(incoming.get(last_ns+100000000, {})) != {'odom','points'})):
            raise ValueError('Incomplete archive beyond the optional final unmatched odom/points pair')
    finally:
        conn.close()


def compare(db, recorded_profile='t119'):
    active = Pipeline(RAW,WEIGHTS,simulation=True,variance_profile='cmu')
    baseline = Pipeline(RAW,WEIGHTS,simulation=True,variance_profile='t119')
    print(json.dumps(dict(protocol='paired_simulation_replay',input=str(db),
                          recorded_profile=recorded_profile,
                          baseline=baseline.info,cmu=active.info)),flush=True)
    seen_raw = set()
    seen_hard = {name:set() for name in ("t119","cmu")}
    for ns,b in synchronized(db):
        pose=b['odom'].pose.pose
        base=matrix(pose.orientation,pose.position)
        world=xyz(b['points'])
        optics=origins(b['points'])
        archive={k:np.asarray(a.data).reshape(241,241).T for k,a in zip(b['ht'].layers,b['ht'].data)}
        info=dict(ns=ns,points_sha256=sha256(b['points'].data).hexdigest(),pose=base[:3,3].tolist())
        packets={}
        for name,pipeline in [('t119',baseline),('cmu',active)]:
            p,_,metrics=pipeline.step(ns,world,base,origins=optics)
            packets[name]=p
            info[name]={k:metrics[k] for k in ('measured','scored','hard','expired','fresh','obstacles')}
            info[name]['near_expired']=metrics['near_base']['expired']
            info[name]['near_hard']=metrics['near_base']['hard']
            ox,oy=p['xy'][:2]
            i,j=np.indices((241,241)); outside=((ox+(.04*(120-i)))**2+(oy+(.04*(120-j)))**2>9.)
            info[name]['scored_outside_3m']=int((p['me']&p['v']&outside).sum())
            raw=(world[:,2]-base[2,3])
            bad=(raw < -.04) | ((raw > .04)&(raw<.885))
            idx=120+np.rint(p['xy'][:2]/.04).astype(int)-np.floor(world[bad,:2].astype('d')*25+.5).astype(int)
            idx=idx[((idx>=0)&(idx<241)).all(axis=1)]
            info[name]['raw_conflicts']=len(idx)
            info[name]['unblocked_conflicts']=int((~p['hard'][tuple(idx.T)]).sum())
            if info[name]['unblocked_conflicts']:
                raise RuntimeError('A direct obstacle failed to veto its registered cell')
            origin = 120+np.rint(p['xy'][:2]/.04).astype(int)
            if name == 't119':
                seen_raw.update(map(tuple,(origin-idx).tolist()))
            seen_hard[name].update(map(tuple,(origin-np.argwhere(p['hard'])).tolist()))
        old,new=packets['t119'],packets['cmu']
        recorded = packets[recorded_profile]
        info['archive_mask_mismatches']={k:int((recorded[k]!=archive[k]).sum()) for k in
                                         ('ph','v','me','ob','fresh','hard','expired')}
        if any(info['archive_mask_mismatches'].values()):
            raise RuntimeError(f'Unmatched archive at {ns}: {info}')
        for name,other in [('t119','cmu'),('cmu','t119')]:
            one,two=packets[name],packets[other]
            changed=[]
            for i,j in np.argwhere(one['hard']&~two['hard']):
                q=tuple((origin-[i,j]).tolist())
                changed.append(dict(xy=q,prior_raw=q in seen_raw,other_latched=q in seen_hard[other],
                                    other_veto=bool(two['ob'][i,j]), other_measured=bool(two['me'][i,j]),
                                    own_z=float(one['h'][i,j]) if np.isfinite(one['h'][i,j]) else None,
                                    other_z=float(two['h'][i,j]) if np.isfinite(two['h'][i,j]) else None))
            info[name]['hard_differences']=changed
        both=old['v']&old['me']&new['v']&new['me']
        a=old['s'][:,both];b=new['s'][:,both]
        info.update(common_score_cells=int(both.sum()),
                    hard_old_only=int((old['hard']&~new['hard']).sum()),
                    hard_new_only=int((new['hard']&~old['hard']).sum()),
                    score_gates={str(t):{'lost_rejection':int(((a<t)&(b>=t)).sum()),
                                         'new_rejection':int(((a>=t)&(b<t)).sum())} for t in (.5,.65)})
        print(json.dumps(info),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db',type=Path)
    parser.add_argument('--recorded-profile', choices=('t119','cmu'), default='t119')
    args = parser.parse_args()
    compare(args.db, args.recorded_profile)
