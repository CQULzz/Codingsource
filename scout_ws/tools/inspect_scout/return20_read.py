"""Offline 20 s handoff reader. Currently admitted: two sealed exploration prefixes only.

The last observation is ingested BEFORE the old v201 decision. No planner, replay,
simulator, browser, ROS, network, GPU, or unsealed directory discovery. No writes.
"""
from collections import defaultdict
from dataclasses import dataclass
from itertools import islice
from math import atan2, ceil, cos, dist, fsum, hypot, remainder, sin, tau
from pathlib import Path
from zipfile import ZipFile
import json
import numpy as np

from draw import WS, require
from door_run import digest, aligned
from indoor391_map import read_wire
from indoor391_heading_run import Mission
from sensor_run import command
from tunnel120_run import grid, read_cdr

TICK=100_000_000
CUT=201
S=.04
BASE=Path('/mnt/data/scout_research_20261219/sim77')
PLAN=WS/'evidence/navigation/return_corridor01/PLAN.md'
PLAN_SHA='2d83677d9dba2c0f59994f3a35611afb0598e0b5c8be75eeb54921504b69a174'
# No path, arm wildcard, or CLI override can select a new collection.
ADMITTED={
    'Indoor':('scout39_v31bpair',391,'pair_path_ticks','sim/foreground_v4/indoor391_pair_path_ticks_verified.json',
              '87aa97cf632cb7cd56edd5f09bd18e3d927d3a5b14a89d62421833ee246e009d',
              '7c1ad4ae6bed1e666f670c22a7999aaa76e345b8d0d5cb6be2850914ad8491df'),
    'Tunnel':('tunnel120_relay01/baseline',1201,'baseline','exploration/relay_child_results/baseline.json',
              '1809c7fcfa9746a3783a7489b941424a41163843af3b3a472869127ee9f78b84',
              'e39b9183316230602135d5f39125b1f03af4bb22899423399979bb76aee6cabc')
}

def read(p):return json.loads(p.read_bytes())

def prefix(p,n):
    with p.open('rb') as f:
        data=list(map(json.loads,islice(f,n)))
    require(len(data)==n,'short prefix')
    return data

def admit(scene):
    folder,n,arm,ref,signature,release=ADMITTED[scene]
    p=BASE/folder;review=WS/'evidence'/ref
    require(digest(PLAN)==PLAN_SHA and digest(review)==signature,'unrecognized plan or signed review')
    review=read(review);report=review.get('report',review.get('frozen_report'))
    if arm=='baseline':
        require(review['scored'] and review['arm']==arm and report['primary_eligible'] and not report['problems']
                and Path(review['identity']['trial'])/arm==p and report['run']['release_sha256']==release,'baseline binding')
    else:
        require(review['mode']==arm and review['compared_with_frozen_391_reader'] and
                Path(review['source_folder'])==Path(report['root'])==p,'Indoor study binding')
    require(report['policy']==arm and report['metrics']['complete'] and report['observations']['paired_count']==n
            and report['consumer_archive']['matched_receiver_packets']==2*n and digest(p/'released.json')==release,
            'complete and released study')
    hashes={k+'_sha256':digest(p/'feedback'/(k+('.jsonl' if k=='trajectory' else '.json')))
            for k in ('closed','seal','terminal','trajectory')}
    require(hashes==report['closure'],'signed closure files')
    seal,closed,term,rel=(read(p/k) for k in ('feedback/seal.json','feedback/closed.json','feedback/terminal.json','released.json'))
    require(rel['GPU_use_released'] and rel['owned_simulations_running']==0 and closed['locked'] and term['locked']
            and not term['motion_issued'] and term['frames']==n and term['intervals']==n-1 and
            term['stamp_ns']==closed['stamp_ns']==TICK*n and term['session']==closed['session']==seal['session']
            and seal['complete'] and closed['seal_sha256']==hashes['seal_sha256'] and
            seal['trajectory_sha256']==term['trajectory_sha256']==hashes['trajectory_sha256'] and
            seal['consumer']['files']==report['consumer_archive']['files'],'sealed closure')
    files={**seal['files'],**seal['consumer']['files']}
    require(set(files)=={k+ext for k in ('wire','consumer_cdr','rejection_cdr') for ext in ('.zip','.json')}
            and all(digest(p/k)==h for k,h in files.items()),'all six archive files')
    return p,report,dict(review=signature,closure=hashes,release=release,archives=files)

# Independent closed-square/rectangle overlap. Only pure yaw or pure translation
# of actual consecutive measurements is accepted, never a joined-up route.
DX,DY=(a.flatten() for a in np.mgrid[-19:20,-19:20])
def sweep(a,b):
    x,y,h=b
    if a is None:a=b
    ax,ay,ah=a;d=hypot(x-ax,y-ay);theta=remainder(h-ah,tau)
    require(d<=.060000001 and abs(theta)<=.120000001 and (d<1e-9 or abs(theta)<1e-9),'unregistered joint motion')
    require(abs((x-ax)*sin(ah)-(y-ay)*cos(ah))<1e-8,'lateral drift')
    # .485 and .37 are the conservative planning half-extents, not CAD dimensions.
    A=.485;B=.37
    def rect(u,v,t,aa,bb):
        i,j=round(u/S),round(v/S);cx,cy=DX+i,DY+j
        px,py=cx*S-u,cy*S-v;c,s=cos(t),sin(t);rad=S*.5*(abs(c)+abs(s))+1e-12
        ok=((np.abs(px)<=aa*abs(c)+bb*abs(s)+S*.5+1e-12)&
            (np.abs(py)<=aa*abs(s)+bb*abs(c)+S*.5+1e-12)&
            (np.abs(px*c+py*s)<=aa+rad)&(np.abs(-px*s+py*c)<=bb+rad))
        return set(zip(cx[ok].tolist(),cy[ok].tolist()))
    if abs(theta)<1e-9:return rect((x+ax)*.5,(y+ay)*.5,ah,A+d*.5,B)
    n=max(12,ceil(abs(theta)/(atan2(1,2)/12)-1e-12));step=theta/n
    pad=2*hypot(A,B)*sin(abs(step)/4)+1e-12
    cells=rect(ax,ay,ah,A,B)|rect(x,y,h,A,B)
    for k in range(n):cells.update(rect(ax,ay,ah+(k+.5)*step,A+pad,B+pad))
    return cells

def xyset(mask,o):
    xx,yy=np.nonzero(mask)
    return frozenset(zip((xx-o).tolist(),(yy-o).tolist()))

def prior(q):return (abs(q[0]*4)+2)**2+(abs(q[1]*4)+2)**2<=300**2
PRIOR=frozenset((x,y) for x in range(-75,76) for y in range(-75,76) if prior((x,y)))
require(len(PRIOR)==17393,'prior footprint')

def validate_motion(a,b,ds,da):
    require(abs(ds)<=.060000001 and abs(da)<=.120000001 and (not ds or not da),'unsupported command')
    require(aligned([a[0]+ds*cos(a[2]),a[1]+ds*sin(a[2]),a[2]+da],b),'entity inconsistent with actual command')

@dataclass(frozen=True)
class Trigger:
    scene:str
    provenance:dict
    poses:tuple
    commands:tuple
    measured:frozenset
    direct:frozenset
    denied:frozenset
    hard:frozenset
    footprint:frozenset
    scored:frozenset
    cells_by_version:tuple
    packet_pair_sha:tuple
    @property
    def untraversed(self):return self.direct-self.footprint
    @property
    def prior_only(self):return PRIOR-self.direct-self.denied
    @property
    def origin(self):return self.poses[0]
    @property
    def trigger(self):return self.poses[-1]
    def static_reference(self):
        # Same heading, reverse interval order, invert both signed commands.
        # No shortcut, collision/passability claim, or predicted sensor measurement.
        poses=self.poses[::-1];commands=tuple((-s,-t) for s,t in self.commands[::-1])
        for a,b,(ds,da) in zip(poses[:-1],poses[1:],commands,strict=True):validate_motion(a,b,ds,da)
        return dict(kind='static_original_reverse_R',poses=poses,commands=commands,executed=False,
                    feasibility=None,waiting=sum(not ds and not da for ds,da in commands))
    def counts(self):
        return dict(scene=self.scene,source='sealed exploration prefix only',cut=CUT,time_s=(CUT-1)*TICK/1e9,
            initial=self.origin,trigger=self.trigger,issued_outbound=len(self.commands),
            outbound_m=fsum(abs(a) for a,b in self.commands),swept=len(self.footprint),
            direct=len(self.direct),measured=len(self.measured),direct_untraversed=len(self.untraversed),
            veto=len(self.denied),prior_only=len(self.prior_only),reference_waits=self.static_reference()['waiting'],
            predicted_return=None,executed_return=None,added_measured=None,changed_route=None,stopped_at_origin=None)

def read_prefix(scene):
    p,report,proof=admit(scene)
    tr=prefix(p/'feedback/trajectory.jsonl',CUT)
    receiver,consumer,wire=(read(p/k) for k in ('rejection_cdr.json','consumer_cdr.json','wire.json'))
    require(all(q['complete'] for q in (receiver,consumer,wire)),'stream incomplete')
    by_stamp=defaultdict(list)
    for item in wire['messages']:
        if item['stamp_ns']<CUT*TICK:by_stamp[item['stamp_ns']].append(item)
    require(set(by_stamp)=={v*TICK for v in range(1,CUT)},'source issue stamps')
    world=Mission();poses=[];commands=[];counts=[];pair_sha=[];driven=set();wp=0;active=None
    with ZipFile(p/'rejection_cdr.zip') as r,ZipFile(p/'consumer_cdr.zip') as c,ZipFile(p/'wire.zip') as z:
        for v,t in enumerate(tr,1):
            ns=v*TICK;pack={};hashes=[]
            require(t['stamp_ns']==ns,'entity stamps')
            for k in ('ht','odom'):
                i,j=(idx['frames'][str(ns)]['/scout/'+k] for idx in (receiver,consumer))
                pack[k]=read_cdr(r,i,ns)
                require(pack[k]==read_cdr(c,j,ns),'CDR pairs')
                hashes.append(i['sha256'])
            pair_sha.append(tuple(hashes))
            od=read_wire(pack['odom'],'odom',ns)[0];pose=(*od['xyz'][:2],od['yaw'])
            require(aligned(pose,t['odom_xyyaw']) and aligned(pose,[t['x'],t['y'],t['yaw']]),'entity/odom')
            if v>1:
                signed=t['signed_m'],t['turn_rad']
                require(t['source_version']==v-1 and t['nav_ack_ns']==t['source_plan_ns']==ns-TICK,'source linkage')
                validate_motion(poses[-1],pose,*signed);commands.append(signed)
            hit=sweep(poses[-1] if poses else None,pose);driven.update(hit);poses.append(pose)
            ht,centre=grid(pack['ht'],ns,pose);world.ingest(ht,centre)
            measured=int(world.me.sum());counts.append(measured)
            require(measured==report['observations']['cell_counts'][v-1],'observed area')
            if v==CUT:break  # Never consume the original v201 decision or v202 observation.
            packet={}
            for item in by_stamp[ns]:
                k=item['topic'].split('/')[-1]
                if k=='execution_status':continue
                require(k not in packet,'duplicate wire topic')
                packet[k]=read_wire(read_cdr(z,item,ns),k,ns)[0]
            require(set(packet)=={'path','actions','navigation_status'},'outgoing tuple')
            n=packet['navigation_status'];nxt=tr[v];path=[(x,y,a) for x,y,_,a in packet['path']]
            require(n==nxt['source_status'] and v==n['version'] and ns==n['stamp_ns']==n['map_ns']==n['plan_ns']
                and aligned(pose,n['measured_pose']) and packet['actions']=={k:n[k] for k in ('stamp_ns','version','plan_ns','ok','word')}
                and bool(path)==n['ok'] and len(path)==n['path_poses'] and (not path or aligned(path[0],pose)),
                'navigation receipt')
            if active!=path or t['state']!='tracking':wp=int(len(path)>1)
            active=path;wp,ds,da=command(pose,path,wp)
            require(dist((ds,da),(nxt['signed_m'],nxt['turn_rad']))<1e-7,'signed next command')
            supported=sum(bool(world.direct[world.ix(q)]) for q in driven)
            require(n['direct']==int(world.direct.sum()) and n['measured_cells']==measured and
                    n['veto']==int(world.veto.sum()) and n['untraversed_cells']==n['direct']-supported and
                    len(hit)==n['executed_support_cells'] and n['prior_cells']==len(PRIOR) and
                    n['executed_prior_cells']==sum(not world.direct[world.ix(q)] for q in hit),'measured sweep v'+str(v))
    require(len(poses)==CUT and len(commands)==CUT-1 and aligned(poses[0],(0.,0.,0.)),'continuous twenty seconds')
    return Trigger(scene,proof,tuple(poses),tuple(commands),xyset(world.me,world.o),xyset(world.direct,world.o),
        xyset(world.veto,world.o),xyset(world.hard,world.o),frozenset(driven),xyset(np.isfinite(world.scores[4]),world.o),
        tuple(counts),tuple(pair_sha))

if __name__=='__main__':
    for name in ADMITTED:print(json.dumps(read_prefix(name).counts(),allow_nan=False),flush=True)
