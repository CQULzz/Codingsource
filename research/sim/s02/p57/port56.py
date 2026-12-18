"""C71 trusted step interface. No ROS import, file access or process on import."""
from dataclasses import dataclass, fields
import hashlib, json, math, time

T = 100_000_000
Z = -.005843221999999981
RIG = 'c47a79ba0b55f3e6040b28465e908f58234cc550d5dc27cb5f8ba901262624bb'
RIG_CONFIG = 'fec8ed9b6ea299ed4f4ccf0f1f2f32b96d3b6563583f1d6917c9d5a5bb7a5a92'
MESH = '0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
REST = ((T,0.,0.),)
BASE = 'scout_sim/base_footprint'
SCHEMA = [('p','<f4',(3,)),('id','<u4'),('off','<u4'),('o','<f4',(3,)),('d','<f8')]
NAMES = ('x','y','z','beam_id','offset_ns','origin_x','origin_y','origin_z','range')


def need(test,msg):
    if not test: raise ValueError(msg)


def digest(obj):
    return hashlib.sha256(json.dumps(obj,sort_keys=True,separators=(',',':'),
                                     ensure_ascii=True,allow_nan=False).encode()).hexdigest()


def _leg(dt,d,a):
    need(type(dt) is int and 0<dt and type(d) in (int,float) and type(a) in (int,float)
         and math.isfinite(d+a) and not(d and a),'interval or mixed motion')
    need(abs(d)*1e9<=dt+.5+1.e-6 and abs(a)/(math.pi/2)*1e9<=dt+.5+1.e-6,'integer duration')


def wire_parts(parts):
    """Match Order.check_input and r21.parts_ok, including cumulative cancellation."""
    need(type(parts) in (list,tuple) and 1<=len(parts)<=256,'parts')
    prev=0; d=a=0.; out=[]
    for leg in parts:
        need(type(leg) in (list,tuple) and len(leg)==3,'part shape')
        t,l,b=leg
        need(type(t) is int and prev<t<=T,'part stamp')
        _leg(t-prev,l,b)
        nd=d+float(l); na=a+float(b)
        _leg(t-prev,nd-d,na-a)
        need((not l or nd!=d) and (not b or na!=a),'wire lost nonzero increment')
        out.append((t,nd-d,na-a));prev,d,a=t,nd,na
    need(prev==T,'partial packet')
    return tuple(out)


def pack(primitives, *, tail_ns):
    """Pure packetization only. No invented idle time or safety approval."""
    need(type(primitives) in (tuple,list) and primitives and
         type(tail_ns) is int and 0<=tail_ns<T,'explicit residual stop')
    packets=[]; packet=[]; used=0
    for row in primitives:
        need(type(row) is dict and {'cmd','ds_m','dyaw_rad','dt_ns'}<=row.keys(),'N82 fields')
        label,d,a,dt=(row[k] for k in ('cmd','ds_m','dyaw_rad','dt_ns'))
        _leg(dt,d,a)
        need(type(label) is str and label and dt<=4200*T,'primitive bounds')
        if label in ('F','R','+','-','W'):
            goal='F' if d>0 else 'R' if d<0 else '+' if a>0 else '-' if a<0 else 'W'
            need(goal==label,'command sign')
        # Arbitrary yaw labels describe geometry only. The approval binds numerical values.
        old=0; last_d=last_a=0.
        while old<dt:
            take=min(T-used,dt-old); old+=take; used+=take
            cd,ca=(float(d),float(a)) if old==dt else (d*(old/dt),a*(old/dt))
            packet.append((used,cd-last_d,ca-last_a));last_d,last_a=cd,ca
            need(len(packet)<=256 and len(packets)<4200,'bound on wire storage')
            if used==T:
                wire_parts(packet); packets.append(tuple(packet)); packet=[];used=0
    need((used+tail_ns)%T==0,'unpaid partial last packet')
    if tail_ns:
        packet.append((T,0.,0.)); wire_parts(packet); packets.append(tuple(packet))
    need(1<=len(packets)<=4200,'registered transport horizon')
    return tuple(packets)


def _stamp(stamp):
    need(type(stamp.sec) is int and stamp.sec>=0 and type(stamp.nanosec) is int and
         0<=stamp.nanosec<10**9,'stamp fields')
    return stamp.sec*10**9+stamp.nanosec


def _pose(msg,z):
    q=msg.orientation; p=msg.position
    need(all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and
         abs(p.z-z)<1.e-7 and abs(q.x)+abs(q.y)+abs(1-q.z*q.z-q.w*q.w)<1.e-7,'nonplanar base')
    return p.x,p.y,math.remainder(2*math.atan2(q.z,q.w),math.tau)


def _match(a,b):
    need(len(a)==len(b)==3 and all(map(math.isfinite,(*a,*b))) and
         max(abs(a[0]-b[0]),abs(a[1]-b[1]),abs(math.remainder(a[2]-b[2],math.tau)))<2.e-7,
         'body mismatch')


def _end(start,gear,effective):
    x,y,h=start
    for t,d,a in effective:
        x+=d*math.cos(h); y+=d*math.sin(h); h=math.remainder(h+a,math.tau)
        if d: gear=1 if d>0 else -1
    return (x,y,h),gear


def _body(cmd,clock,od,cloud,reply,begin,parts,effective,start,gear):
    need(_stamp(cmd.header.stamp)==begin and cmd.header.frame_id==BASE and
         list(cmd.joint_names)==['signed_distance_m','yaw_rad'] and len(cmd.points)==len(parts),
         'command header')
    d=a=0.
    for (u,l,b),point in zip(parts,cmd.points,strict=True):
        d+=l; a+=b
        need(_stamp(point.time_from_start)==u and list(point.positions)==[d,a] and
             not point.velocities and not point.accelerations and not point.effort,'command changed')
    t=begin+T
    need(_stamp(clock.clock)==_stamp(od.header.stamp)==_stamp(cloud.header.stamp)==
         _stamp(reply.header.stamp)==t,'end stamps')
    need(od.header.frame_id==cloud.header.frame_id=='map' and od.child_frame_id==BASE and
         reply.success and reply.state.name in ('','scout_lab') and reply.header.frame_id=='world','frames')
    pose=_pose(od.pose.pose,Z); physical=_pose(reply.state.pose,Z)
    expected,lastgear=_end(start,gear,effective)
    _match(physical,pose);_match(expected,pose);_match(expected,physical)
    _,l,b=effective[-1]; dt=(T-(effective[-2][0] if len(effective)>1 else 0))*1.e-9
    v=od.twist.twist
    need(abs(v.linear.x-l/dt)+abs(v.angular.z-b/dt)<1.e-8 and
         v.linear.y==v.linear.z==v.angular.x==v.angular.y==0.,'last twist')
    return pose,lastgear,physical


def _cloud(c):
    import numpy as np
    need(c.height==1 and 0<c.width<=48845 and not c.is_bigendian and c.is_dense and
         c.point_step==40 and c.row_step==40*c.width==len(c.data),'PointCloud2 size')
    need([(f.name,f.offset,f.datatype,f.count) for f in c.fields]==
         [(n,4*i,6 if i in (3,4) else 8 if i==8 else 7,1) for i,n in enumerate(NAMES)],'PointCloud2 type')
    b=bytes(c.data)  # immutable backing, detached from the loaned ROS message
    p=np.frombuffer(b,dtype=np.dtype(SCHEMA))
    need(not p.flags.writeable and p.flags.c_contiguous and
         np.all(p['id'][1:]>p['id'][:-1]) and p['id'][-1]<57600 and
         np.all(p['off'][1:]>p['off'][:-1]) and p['off'][-1]<T and
         np.isfinite(p['p']).all() and np.isfinite(p['o']).all() and
         np.all((p['d']>=.2)&(p['d']<=15.)),'beam order, origin or range')
    return p,hashlib.sha256(b).hexdigest()


@dataclass(frozen=True,eq=False)
class Frame56:
    i:int
    start_ns:int
    end_ns:int
    start_pose:tuple
    end_pose:tuple
    z:float
    rig_id:str
    points:object
    cloud_sha256:str
    received_mono_ns:int
    run_id:str
    scene:str
    frame_id:str
    start_gear:int
    gear:int
    parts:tuple
    effective:tuple
    command_sha256:str
    stream_sha256:str
    parent_sha256:str
    rig_config_sha256:str
    entity_pose:tuple

    @property
    def start_xyz_yaw(self):
        return (*self.start_pose[:2],self.z,self.start_pose[2])
    @property
    def end_xyz_yaw(self):
        return (*self.end_pose[:2],self.z,self.end_pose[2])
    def metadata(self):
        return {f.name:getattr(self,f.name) for f in fields(self) if f.name!='points'}


class Link56:
    """Private trusted wrapper. Upstream must attest rolling calibration and admission."""
    def __init__(self,native,run_id):
        need(type(run_id) is str and run_id.strip() and native.index==0 and native.z==Z and
             native.rig.identity==RIG and native.case['mesh']==MESH and
             native.case['room']=='indoor' and native.case['initial']==[0.,0.,0.],'registered root')
        _match(native.model,(0.,0.,0.))
        self.native=native;self.run_id=run_id;self.i=0;self.gear=0;self.failed=False
        self.parent=digest(['P56v1',run_id,'indoor',RIG,RIG_CONFIG,MESH,Z,tuple(native.model)])
        self.last=tuple(native.model)


def receive(adapter,i,parts):
    """Paid receipt boundary. This is not the public policy interface."""
    link=adapter
    need(type(link) is Link56 and not link.failed and type(i) is int and i==link.i==link.native.index,
         'stale, failed or duplicate step')
    link.failed=True
    native=link.native
    effective=wire_parts(parts)
    parts=tuple((u,float(l),float(b)) for u,l,b in parts)
    need(i or parts==REST,'only stationary startup')
    start=tuple(native.model); _match(start,link.last)
    command=digest([link.parent,link.run_id,i,parts])
    cmd,clock,od,cloud,reply=native(i,parts)
    need(native.index==i+1 and not native.failed and not native.closed,'uncommitted step')
    pose,gear,physical=_body(cmd,clock,od,cloud,reply,i*T,parts,effective,start,link.gear)
    _match(native.model,physical)
    points,blob=_cloud(cloud)
    need(hashlib.sha256(native.raw_view(i)).hexdigest()==blob,'mismatched original bytes')
    # Check the actual calibrated ID/time pairs and all rolling rays in the trusted adapter.
    native.verify_rays(i,points,start,effective)
    stream=digest([link.parent,link.run_id,i,command,blob,start,pose,physical,link.gear,gear])
    out=Frame56(i,i*T,(i+1)*T,start,pose,Z,RIG,points,blob,time.monotonic_ns(),
                link.run_id,'indoor','map',link.gear,gear,parts,effective,
                command,stream,link.parent,RIG_CONFIG,physical)
    link.parent=stream;link.i+=1;link.gear=gear;link.last=physical;link.failed=False
    return out
