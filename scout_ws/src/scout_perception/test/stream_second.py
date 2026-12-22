"""Read-only streaming audit for the complete preselected real recording."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
import os
from pathlib import Path
from time import monotonic
import gzip

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message

from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_navigation.motion import geometry
from scout_navigation.terrain import Mission
from scout_navigation.engine import ingress,quantize
from scout_perception.bag import frames,time_ns,matrix
from scout_perception.upstream import WEIGHT


def require(ok,name):
    if not ok:
        raise ValueError(name)


def preflight(folder):
    pre=json.loads((folder/'preflight.json').read_text())
    db=Path(pre['selected'])
    row=next(r for r in pre['candidates'] if r['folder']==str(db))
    require(sha256((db/'metadata.yaml').read_bytes()).hexdigest()==row['metadata_sha256'],'input metadata')
    return db,row['clouds_bracketed_by_stamp']


class Stream(Node):
    def __init__(self,folder,count):
        super().__init__('scout_real_complete_observer')
        self.folder=folder
        self.count=count
        self.n=0
        self.last=-1
        self.pending={}
        self.done=set()
        self.mission=None
        self.time=monotonic()
        qos=QoSProfile(depth=8,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name,cls in [('ht',GridMap),('odom',Odometry),('navigation_status',String)]:
            self.create_subscription(cls,'/scout/'+name,lambda msg,k=name:self.accept(k,msg),qos)

    def accept(self,key,msg):
        if key=='navigation_status':
            msg=json.loads(msg.data)
            t=msg['stamp_ns']
        else:
            require(msg.header.frame_id=='map','wire frame')
            t=stamp_ns(msg.header)
        group=self.pending.setdefault(t,{})
        require(t>self.last and key not in group and len(self.pending)<=8,'unpaired stream')
        group[key]=msg
        while self.pending and len(self.pending[min(self.pending)])==3:
            t=min(self.pending)
            self.process(t,self.pending.pop(t))

    def process(self,t,g):
        self.last=t
        self.n+=1
        self.time=monotonic()
        ht,odom,s=g['ht'],g['odom'],g['navigation_status']
        pose=odom.pose.pose
        p=decode_grid(ht)
        require(s['version']==self.n and s['prior_cells']==0 and s['search_profile']=='baseline'
                and odom.child_frame_id=='base_footprint' and s['status']!='input_rejected'
                and np.allclose(xytheta(pose),s['measured_pose'][:3],rtol=0,atol=1e-9),'stream metadata')
        valid=p['me']&p['v']&~p['ob']
        require(np.array_equal(p['me'],p['ph']) and np.all(np.isfinite(p['s'])==valid[None]),'wire mask')
        origin=120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int)
        fixed=tuple(s['measured_pose'])
        root=(*quantize(fixed[:3]),fixed[3])
        if self.mission is None:
            self.mission=Mission('complete',root,sim_prior=False,start_xy=fixed[:2])
        m=self.mission
        m.ingest_ht(p,task=m.task,parent=m.version,root=root)
        require(not m.prior and not m.low and len(m.direct)==s['direct'],'mission support')
        bridge,why=ingress(m.layer,fixed)
        require(bool(bridge)==(s['status']!='unsafe_ingress'),'ingress result')
        if not bridge:
            require(json.loads(json.dumps(why))==s['why'],'ingress reason')
        body=geometry((0.,0.),fixed,(0.,0.))[0]
        missing=body-m.direct
        failures=Counter()
        for q in missing:
            i,j=origin-q
            failures['current_hard' if p['hard'][i,j] else 'quality' if p['ob'][i,j] else
                     'historical_hard' if q in m.hard else 'latched_quality' if q in m.veto else
                     'lost' if q in m.measured_seen else 'never']+=1
        marks=[]
        for label,condition in [('first',self.n==1),('first_rejection',not s['ok']),
                ('first_body_complete',not missing),('first_ingress',bridge),('first_lock',s['auto_locked']),
                ('first_path',s['ok']),('first_post_lock_rejection',s['auto_locked'] and not s['ok']),
                ('last',self.n==self.count)]:
            if condition and label not in self.done:
                marks.append(label)
                self.done.add(label)
        payload=serialize_message(ht)
        output=dict(frame=self.n,ns=t,sha256=sha256(payload).hexdigest(),measured=int(p['me'].sum()),
                    scored=int(valid.sum()),base=matrix(pose.orientation,pose.position).tolist(),
                    body=len(body),missing=len(missing),failure_categories=dict(failures),ingress=bool(bridge),
                    state=s['status'],why=s['why'],locked=s['auto_locked'],target=s.get('requested_goal'),
                    ok=s['ok'],poses=s['path_poses'],path_m=s['path_m'],snapshot=marks)
        if marks:
            path=self.folder/f'grid_{self.n:04}.cdr.gz'
            with gzip.open(path,'xb',compresslevel=1) as file:
                file.write(payload)
        print(json.dumps(output,allow_nan=False),flush=True)


def listen(folder):
    _,count=preflight(folder)
    require(os.getenv('ROS_DOMAIN_ID')=='86' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
            and not os.getenv('ROS_DISCOVERY_SERVER'),'domain')
    rclpy.init(args=[])
    node=Stream(folder,count)
    try:
        print(json.dumps(dict(ready=True,count=count)),flush=True)
        while node.n<count:
            rclpy.spin_once(node,timeout_sec=.25)
            require(monotonic()-node.time<120,'incomplete stream')
        require(not node.pending,'unmatched trailing stamps')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def verify(folder):
    db,count=preflight(folder)
    head,*rows=map(json.loads,(folder/'capture.jsonl').read_text().splitlines())
    main=[json.loads(line) for line in (folder/'replay.jsonl').read_text().splitlines()]
    plans=[r['result'] for r in main if r['topic']=='navigation_status']
    gpu=[json.loads(l.split('[scout_perception]: ',1)[1]) for l in (folder/'replay.log').read_text().splitlines()
         if '[scout_perception]: {' in l]
    device,=[r for r in gpu if r.get('weight_sha256')]
    process=[r for r in gpu if 'process_publish_ms' in r]
    ack=[r for r in gpu if 'ack_ns' in r]
    require(head['count']==len(rows)==count and device['weight_sha256']==WEIGHT,'frame count or weight')
    snapshots={}
    hist=Counter()
    locked=None
    previous=None
    transitions=[]
    hashes={}
    for n,(r,p,a,s,packet) in enumerate(zip(rows,process,ack,plans,frames(db),strict=True),1):
        cloud,base,_,_,span=packet
        t=time_ns(cloud)
        require(n==s['version']==r['frame']==p['frame']==a['frame'] and
                t==r['ns']==p['ns']==a['ack_ns']==s['stamp_ns'] and span[0]<=t<=span[1]
                and span[1]-span[0]<=250000000 and p['source']=='bag'
                and np.allclose(r['base'],base,atol=1e-9,rtol=0),'sensor and receipt')
        require(p['measured']==r['measured'] and p['scored']==r['scored'] and s['prior_cells']==0
                and s['status']==r['state'] and s['ok']==r['ok'] and s['auto_locked']==r['locked']
                and s['path_poses']==r['poses'] and s['why']==r['why'],'listener mismatch')
        if r['locked']:
            if locked is None:
                locked=r['target']
            require(r['target']==locked and locked is not None,'auto goal changed')
        key=(r['state'],r['locked'],r['ingress'])
        if previous!=key:
            transitions.append(dict(frame=n,ns=t,state=key[0],locked=key[1],ingress=key[2]))
            previous=key
        if r['snapshot']:
            path=folder/f'grid_{n:04}.cdr.gz'
            require(sha256(gzip.decompress(path.read_bytes())).hexdigest()==r['sha256'],'stored CDR')
            for label in r['snapshot']:
                require(label not in snapshots,'duplicate event')
                snapshots[label]=n
        hist.update(r['failure_categories'])
        hashes[str(n)]=sha256(cloud.data).hexdigest()
    return dict(bag=str(db),frames=count,device=device,source_sha256=hashes,
                scope='Fixed sensor trajectory. Captured all decisions and stamps. No physical execution.',
                primary_topic_counts=dict(Counter(r['topic'] for r in main)),snapshots=snapshots,
                states=dict(Counter(r['state'] for r in rows)),body_complete=sum(not r['missing'] for r in rows),
                ingress=sum(r['ingress'] for r in rows),locked=sum(r['locked'] for r in rows),goal=locked,
                valid_paths=sum(r['ok'] for r in rows),failure_cell_visits=dict(hist),
                frame_categories=dict(Counter('+'.join(sorted(r['failure_categories'])) or
                                 ('accepted' if r['ingress'] else 'connector') for r in rows)),
                frames_with_categories={k:sum(k in r['failure_categories'] for r in rows) for k in hist},
                transitions=transitions)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['listen','verify'])
    parser.add_argument('folder',type=Path)
    args=parser.parse_args()
    if args.command=='listen':
        listen(args.folder)
    else:
        print(json.dumps(verify(args.folder),indent=2,allow_nan=False))
