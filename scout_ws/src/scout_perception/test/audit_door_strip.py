"""Offline Indoor throat audit at every registered map. No new sensor data, prediction or planner changes."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from zipfile import ZipFile
import json
import numpy as np
from scipy.ndimage import distance_transform_edt
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from scout_navigation.messages import decode_grid,stamp_ns,xytheta
from scout_navigation.motion import template
from scout_navigation import storage
from audit_door_context import file_hash,masks,support_counts,require,TICK

ROOT=Path('/mnt/data/scout_research_20261219/sim77')
X=np.arange(25,34)
Y=np.arange(357,409)
# Starts before front enters opening. Ends at centre y=409 after tail clears.
X0,X1,Y0,Y1=16,42,345,421
BINS=('me','current_hard','current_other','expired','latched_hard','latched_other',
      'never','lost','unavailable','direct','low_prior','low_current','no_score','v_invalid','center_ob',
      'center_not_me','out_of_view','pass_current','pass_history','both_me','has_expired_context')
N=len(BINS)
CASES={'sensor01':783,'detour02':942,'probe01':946}
CUT=-1


def prefix_counts(values):
    p=np.pad(values.astype(np.int32),((1,0),(1,0))).cumsum(0).cumsum(1)
    return p[19:,26:]-p[:-19,26:]-p[19:,:-26]+p[:-19,:-26]


def runs(a,base=0):
    z=np.diff(np.pad(np.asarray(a,dtype=np.int8),1))
    return [[int(i+base),int(j-1+base)] for i,j in zip(np.flatnonzero(z==1),np.flatnonzero(z==-1))]


def ledger(folder):
    meta=json.loads((folder/'rejection_cdr.json').read_text())
    hist=json.loads((folder/'history.json').read_text())
    require(hist['continuous_pairs']==meta['count'] and hist['all_reports_replayable'],'pair count')
    for key in ('rejection_cdr.zip','rejection_cdr.json','receipts.jsonl','trajectory.jsonl'):
        require(file_hash(folder/key)==hist['sha256'][key],'archive changed')
    require(hist['sha256']['rejection_cdr.zip']==meta['sha256'],'index hash')
    traj=list(map(json.loads,(folder/'trajectory.jsonl').read_text().splitlines()))
    receipts=[json.loads(r)['result'] for r in (folder/'receipts.jsonl').read_text().splitlines()]
    require(len(receipts)==meta['count'] and len(traj)==len(receipts)+1,'unpaired trajectory')
    return meta,traj,receipts


def load(z,meta,n):
    def get(name,cls):
        item=meta['frames'][str(n*TICK)]['/scout/'+name]
        raw=z.read(item['name'])
        require(sha256(raw).hexdigest()==item['sha256'],'CDR hash')
        msg=deserialize_message(raw,cls)
        require(msg.header.frame_id=='map' and stamp_ns(msg.header)==n*TICK,'wrong map stamp')
        return msg
    msg=get('ht',GridMap)
    p=decode_grid(msg)
    pose=xytheta(get('odom',Odometry).pose.pose)
    return p,120+np.rint(np.asarray(p['xy'][:2])/.04).astype(int),pose


def audit(folder):
    run=folder.name.removeprefix('indoor_door_')
    if run not in CASES:
        release=json.loads((folder/'released.json').read_text())
        require(release['GPU_use_released'] and not release['owned_simulations_running'],'not sealed')
    meta,traj,receipts=ledger(folder)
    nframes=len(receipts)
    require(nframes==CASES.get(run,nframes),'unexpected horizon')
    down,g1,_=template(4,'F')
    up,g2,_=template(12,'F')
    require(set(down)=={(x,y) for x in range(-9,10) for y in range(-12,14)}==
        {(x,y+1) for x,y in up} and set(g1)=={(0,12,2,50),(0,13,2,50)} and
        {(x,y+1,k,v) for x,y,k,v in g2}=={(0,-12,6,50),(0,-11,6,50)},'geometry changed')
    shape=X1-X0+1,Y1-Y0+1
    wx,wy=np.indices(shape)
    wx+=X0
    wy+=Y0
    status=np.zeros((nframes,2,len(X),len(Y),N),np.int16)
    score=np.full((nframes,2,len(X),Y1-Y0+1),np.nan,np.float32)
    far=np.full((nframes,len(X),Y1-Y0+1),CUT,np.int16)
    expired=np.full_like(far,CUT)
    mirror={key:np.zeros(shape,bool) for key in ('hard','veto','seen','direct','known')}
    latest=np.full((2,*shape),np.nan,np.float32)
    low=np.zeros_like(latest,bool)
    tiles={}
    checked=0
    with ZipFile(folder/'rejection_cdr.zip') as z:
        for t,receipt in enumerate(receipts):
            n=t+1
            p,o,pose=load(z,meta,n)
            require(receipt==traj[n]['source_status'] and receipt['version']==n and
                traj[t]['stamp_ns']==receipt['stamp_ns']==traj[n]['source_plan_ns']==n*TICK and
                np.allclose(traj[t]['odom_xyyaw'],pose,rtol=0,atol=1.e-8),'pose/ack mismatch')
            source,valid=masks(p)
            storage.update(tiles,*map(int,o),p['me'],p['ob'],p['hard'],p['fresh'],valid,p['s'])
            require(len(storage.Cells(tiles,'direct'))==receipt['direct'] and
                    len(storage.Cells(tiles,'veto'))==receipt['veto'],'mission history differs')
            i,j=o[0]-wx,o[1]-wy
            here=(i>=0)&(i<241)&(j>=0)&(j<241)
            idx=i.clip(0,240),j.clip(0,240)
            crop={k:p[k][idx]&here for k in ('me','ob','hard','fresh','expired','v')}
            m=mirror
            m['known']|=here
            m['hard']|=crop['hard']
            m['veto']&=~crop['fresh']
            m['veto']|=crop['ob']|m['hard']
            m['seen']|=crop['me']
            m['direct'][here]=crop['me'][here]&~m['veto'][here]
            current=p['s'][[2,6]][:,idx[0],idx[1]]
            current[:,~here]=np.nan
            latest[:,here]=current[:,here]
            score[t]=current[:,9:18]
            full=here&(i>=31)&(i<=209)&(j>=31)&(j<=209)
            if full.any():
                near=distance_transform_edt(~source)*.04<=.25
                f=support_counts(~near)
                e=support_counts(p['expired'])
                require(np.array_equal((f<=260)&(e==0),p['v'][31:-31,31:-31]),'context validity')
                checked+=f.size
                src=full[9:18]
                at=i[9:18][src]-31,j[9:18][src]-31
                far[t][src]=f[at]
                expired[t][src]=e[at]
            def fill(name,field):
                status[t,...,BINS.index(name)]=prefix_counts(field)
            fill('me',crop['me'])
            fill('current_hard',crop['hard'])
            fill('current_other',crop['ob']&~crop['hard'])
            fill('expired',crop['expired'])
            fill('latched_hard',m['hard']&~crop['hard'])
            fill('latched_other',m['veto']&~m['hard']&~crop['ob'])
            fill('never',m['known']&~m['seen']&~m['veto'])
            fill('lost',m['seen']&~m['direct']&~m['veto'])
            fill('unavailable',~here)
            fill('direct',m['direct'])
            for side,ofs in enumerate((24,0)):
                sl=np.s_[9:18,ofs:ofs+len(Y)+1]
                def pair(name,field,reduce=np.maximum):
                    status[t,side,:,:,BINS.index(name)]=reduce(field[:,:-1],field[:,1:])
                v=current[side][sl]
                past=low[side][sl]
                pair('low_prior',past)
                pair('low_current',v<.50)
                pair('no_score',~np.isfinite(v))
                pair('v_invalid',here[sl]&~crop['v'][sl])
                pair('center_ob',crop['ob'][sl])
                pair('center_not_me',here[sl]&~crop['me'][sl])
                pair('out_of_view',~here[sl])
                pair('both_me',crop['me'][sl],np.minimum)
                pair('has_expired_context',expired[t,:,ofs:ofs+len(Y)+1]>0)
                pair('pass_current',v>=.50,np.minimum)
                pair('pass_history',(latest[side][sl]>=.50)&~past,np.minimum)
            low|=current<.50
            if n%100==0 or n==nframes:
                for name,field in [('veto','veto'),('direct','direct'),('hard','hard'),('measured_seen','seen')]:
                    layer=storage.Cells(tiles,name)
                    require(np.array_equal(m[field],np.array([(int(x),int(y)) in layer for x,y in zip(
                        wx.ravel(),wy.ravel())]).reshape(shape)),'strip storage parity')
    return dict(run=np.array(run),archive_sha256=np.array(meta['sha256']),x=X,y=Y,bins=np.array(BINS),
        status=status,scores=score,far=far,expired=expired,checked=np.array(checked))


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    report=audit(args.folder)
    with args.output.open('xb') as out:
        np.savez_compressed(out,**report)
    print(args.output,report['run'],report['checked'],file_hash(args.output))
