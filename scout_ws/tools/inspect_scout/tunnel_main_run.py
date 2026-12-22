"""Main-installation Tunnel replay. No archived v32 path is read or inferred."""
from collections import defaultdict,Counter
from hashlib import sha256
from math import atan2,cos,sin,pi,hypot,dist,fsum,tau,remainder
from pathlib import Path
import json,sys,re
import numpy as np
from draw import WS,OUT,require
from garage_hits import CDR
from door_run import aligned,digest
from indoor391_map import read_wire
from tunnel120_run import grid,distance
from tunnel193_run import write
from sensor_run import command

BASE=Path('/mnt/data/scout_research_20261219/tunnel_main_01')
REF=WS/'evidence/replay/tunnel_main'
NAME='tunnel_main_01'
GOAL=[-7.68,2.88,-pi/4]
H={};S=.04;TICK=100000000


def pin(p):
    key=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
    if key not in H:H[key]=digest(p)
    return H[key]


def read(p):
    pin(p)
    with p.open('rb') as f:return [json.loads(x) for x in f] if p.suffix=='.jsonl' else json.load(f)


def check_sources():
    q=read(REF/'verified_01.json');post=read(REF/'after_tunnel_main_01.json')
    c=read(BASE/'command.json');rel=read(BASE/'release.json');sw=read(REF/'sweep_01.json')
    manifest=REF.parent/'october_review/main_02/main.json';ident=read(manifest)
    require(pin(manifest)==c['sha256'][str(manifest)] and c['source_commit']==ident['main_commit']=='32d4079'
        and c['args']==['ros2','launch','scout_bringup','navigation.launch.py','scene:=tunnel','goal:=-7.68,2.88,-0.7853981633974483']
        and post['free'] and post['release']==pin(BASE/'release.json') and not rel['remaining']
        and rel['launch']['launch_rc']==0 and rel['stop']=='confirmed_terminal' and
        all(pin(Path(k))==h for k,h in q['hashes'].items()) and sw['ok'] and
        sw['trajectory_sha256']==pin(BASE/'sim/trajectory.jsonl') and sw['mesh_sha256']==pin(BASE/'sim/gazebo_mesh.f64'),
        'main installation and released process')
    text=Path(rel['events']['log']).read_text()
    exited={k:int(v) for k,v in re.findall(r'\[INFO\] \[([\w.-]+)\]: process has finished cleanly \[pid (\d+)\]',text)}
    require(exited==q['clean_pids']=={k:i['pid'] for k,i in read(BASE/'children.json')['children'].items()}
        and len(exited)==6 and 'escalating to' not in text,'six exits including execute_path.py')
    for mod in ('motion','lattice'):
        path='src/scout_navigation/scout_navigation/'+mod+'.py'
        require(pin(WS/path)==ident['targets'][path],'main motion geometry')
    sys.path.insert(0,str(WS/'src/scout_navigation'))
    from scout_navigation import motion
    sys.path.pop(0)
    return motion,q,c['source_commit']


def occupancy(raw,ns):
    r=CDR(raw,ns)
    sec,nano,res,w,h=[r.number(f) for f in 'iIfII']
    x,y,z,a,b,c,d=[r.number('d') for _ in range(7)]
    require(abs(res-S)<1e-7 and (a,b,c,d)==(0.,0.,0.,1.) and w*h==r.number('I'),'world grid')
    i,j=round(x/S+.5),round(y/S+.5)
    data=np.frombuffer(r.take(w*h),dtype=np.int8).reshape(h,w)
    require(dist((x,y),((i-.5)*S,(j-.5)*S))<1e-7 and 0<=len(r.data)-r.at<4,'occupancy alignment')
    return (i,j),data


def path(raw,ns):
    return [[x,y,t] for x,y,_,t in read_wire(raw,'path',ns)[0]]


def analyse(m,raw,frames,q,hits):
    f=frames[130];a,center,seen,undriven,prior,measured,global3,local3=raw
    poses=f['path'];nodes=f['global_path'];word=f['word'];reads=set();body=set()
    require(len(poses)==99 and len(nodes)==5 and word=='R'*72+'--'+'R'*24 and
            f['connectors']==['primitives']*4 and all(aligned(p,z[:2]+[z[3]]) for p,z in zip(nodes,global3)),
            'directly serialized route')
    for u,v,op in zip(poses,poses[1:],word):
        i,j=round(u[0]/.04),round(u[1]/.04)
        h=next(k for k,t in enumerate(m.T.TH) if aligned([i*.04,j*.04,t],u))
        x,y,k=m.T.step((i,j,h),op)
        require(aligned((x*.04,y*.04,m.T.TH[k]),v),'CDR primitive')
        b,r,_=m.template(h,op)
        body.update((i+x,j+y) for x,y in b);reads.update((i+x,j+y,k,z) for x,y,k,z in r)
    loc=lambda xy:(xy[0]-center[0]+120,xy[1]-center[1]+120)
    require(all(all(0<=p<241 for p in loc(xy)) and a['me'][loc(xy)] and
        hypot(max(0,abs(xy[0])*S-.02),max(0,abs(xy[1])*S-.02))>3 for xy in body),'local measured body')
    def val(src,xy):
        (x,y),r=src;i,j=xy[0]-x,xy[1]-y
        return int(r[j,i]) if 0<=j<r.shape[0] and 0<=i<r.shape[1] else -1
    new={z for z in body if val(undriven,z)==100}
    require(all(val(seen,z)==0 for z in body) and not new&prior and
        body-prior==new and len(new)==q['first_full_measured_undriven']==2182 and
        len(body)==2693 and len(reads)==148,'already measured vs undriven')
    scores=[]
    for x,y,k,z in sorted(reads):
        value=float(a['s'+str(k)][loc((x,y))]);require(value>=z/100,'invalid gate')
        scores.append([x,y,k,z,value])
    require(abs(min(r[-1]-r[-2]/100 for r in scores)-f['margin'])<1e-6,'scored margins')
    # These indices are computed from the raw global Path, not from later path counts.
    indices=[];at=0
    for node in nodes:
        at=next(i for i in range(at,len(poses)) if aligned(poses[i],node));indices.append(at);at+=1
    v=131;matched=[]
    for pose in poses:
        v=next(i for i in range(v,235) if aligned(pose,frames[i-1]['pose']))
        matched.append(v);v+=1
    require(matched[0]==131 and matched[-1]==234,'all local poses in order')
    legs=[]
    for i,(l,r) in enumerate(zip(indices,indices[1:])):
        legs.append(dict(start=nodes[i],end=nodes[i+1],begin_v=matched[l],end_v=matched[r],
            from_local=l+1,to_local=r+1,word=word[l:r],connector=f['connectors'][i],
            distance_m=fsum(dist(poses[k][:2],poses[k+1][:2]) for k in range(l,r))))
    # The source evidence above is frozen. Later readbacks never enter the v131 mask.
    later=set().union(*hits[131:234])
    discrete=set().union(*(m.measured_sweep(None,z['pose']) for z in frames[131:234]))
    require(len(new&discrete)==q['discrete_later_overlap']==2169,'later discrete overlap')
    crop=(-217,-80,28,91)
    def pixel(x,y):
        key=x,y
        if key in new:return '4'
        if key in body:return '3'
        return {100:'2',0:'1',-1:'0'}[val(seen,key)]
    rows=[''.join(pixel(x,y) for x in range(crop[0],crop[1]+1)) for y in range(crop[3],crop[2]-1,-1)]
    return dict(v=131,global_xyz_yaw=global3,local_xyz_yaw=local3,legs=legs,global_at_local=[z+1 for z in indices],
        global_hits=[matched[i] for i in indices],local_hits=matched,readers=scores,body=sorted(body),
        new=sorted(new),driven=sorted(body-new),discrete_later=len(new&discrete),
        transition_later=len(new&later),plan_only=sorted(new-later),measured_world_count=measured,
        statuses='0 unknown or outside chart, 1 direct, 2 veto, 3 planned already driven, 4 planned not yet driven',
        crop=crop,rows=rows)


def run():
    m,q,commit=check_sources()
    arrivals=read(BASE/'arrival.jsonl');trace=read(BASE/'sim/trajectory.jsonl')
    by=defaultdict(lambda:defaultdict(list));names=set()
    for r in arrivals:
        v=r['version'];k=r['topic'];n=r['file']
        require(n not in names and Path(n).name==n and v*TICK==r['stamp_ns'],'raw identity')
        by[v][k].append(r);names.add(n)
    require(len(names)==3074 and names=={p.name for p in (BASE/'wire').iterdir()} and len(trace)==len(by)==237
        and Counter(x['topic'] for x in arrivals)==q['topics'],'all raw observer packets')
    frames=[];driven=set();hits=[];last=None;focus=None;before=None
    for v,t in enumerate(trace,1):
        ns=v*TICK;records=by[v];packets={};feed=[]
        for k,items in records.items():
            for r in items:
                b=(BASE/'wire'/r['file']).read_bytes()
                require(sha256(b).hexdigest()==r['sha256'],'capture changed')
                if k=='execution_status':feed.append(read_wire(b,k,ns)[0]);continue
                require(k not in packets,'duplicate packet');packets[k]=b
        od=read_wire(packets['odom'],'odom',ns)[0];pose=[*od['xyz'][:2],od['yaw']]
        require(t['stamp_ns']==ns and aligned(pose,t['odom_xyyaw']) and aligned(pose,[t['x'],t['y'],t['yaw']])
            and all(aligned(e['entity_xyyaw'],pose) and e['sync_nav'] for e in feed),'original entity')
        if v>1:
            src=[e for e in feed if e.get('source_version')==v-1]
            require(len(src)==1 and src[0]['source_version']==v-1 and src[0]['path_stamp_ns']==src[0]['nav_ack_ns']==ns-TICK
                 and src[0]['state']==t['state'],'execution receipt')
        a,center=grid(packets['ht'],ns,pose)
        hit=m.measured_sweep(last,pose);hits.append(hit);driven.update(hit);last=pose
        f=dict(v=v,stamp_ns=ns,t_s=(v-1)*.1,pose=pose,body_margin_m=distance(pose,.465,.35)-3,
            radius_m=hypot(*pose[:2]),receipt_count=len(feed),state=t['state'],next=None,
            raw_sha256={k:[r['sha256'] for r in rows] for k,rows in records.items()})
        frames.append(f)
        if v==237:
            require(set(packets)=={'odom','ht'} and t['state']=='reached','final observation has no new plan');break
        n=read_wire(packets['navigation_status'],'navigation_status',ns)[0]
        act=read_wire(packets['actions'],'actions',ns)[0]
        p,g,history=[path(packets[k],ns) for k in ('path','global_path','trajectory')]
        r=CDR(packets['goal'],ns);x,y,z,i,j,k,w=[r.number('d') for _ in range(7)]
        require(i==j==0 and aligned([x,y,2*atan2(k,w)],GOAL),'published goal')
        nxt=trace[v]
        require(n==nxt['source_status'] and v==n['version']==nxt['source_version'] and
            ns==n['map_ns']==n['plan_ns']==n['stamp_ns']==nxt['nav_ack_ns']==nxt['source_plan_ns'] and
            all(n[k]==a0 for k,a0 in act.items()) and n['ok'] and len(p)==len(n['word'])+1==n['path_poses']
            and aligned(p[0],pose) and aligned(GOAL,n['requested_goal']) and aligned(g[-1],p[-1]) and
            len(history)==v and all(aligned(x,y['pose']) for x,y in zip(history,frames)),
            f'v{v} plans, goals and readbacks')
        obs,und=[occupancy(packets[k],ns) for k in ('observed','untraversed')]
        require(np.count_nonzero(und[1]==100)==n['untraversed_cells'] and
                np.count_nonzero(obs[1]==0)==n['direct'],'published occupancy')
        index,ds,da=command(pose,p,1)
        mode='F' if ds>0 else 'R' if ds<0 else '+' if da>0 else '-' if da<0 else 'S'
        require(abs(ds-nxt['signed_m'])+abs(da-nxt['turn_rad'])<1e-7 and
            aligned([pose[0]+ds*cos(pose[2]),pose[1]+ds*sin(pose[2]),pose[2]+da],nxt['odom_xyyaw'])
            and mode==(n['word'] or 'S')[0],'authorized next readback')
        f.update(path=p,global_path=g,word=n['word'],connectors=n['connectors'],prefix=n['intermediate'],
            goal=n['at_final_goal'],status=n['status'],support=n['swept_support_cells'],prior=n['swept_prior_cells'],
            body_prior=n['executed_prior_cells'],readers=n['directional_gates'],margin=n['gate_margin'],
            measured=n['measured_cells'],undriven=n['untraversed_cells'],prior_gates=n['prior_gates'],
            next=dict(mode=mode,signed_m=ds,turn_rad=da,readback=v+1))
        if v==131:
            require(all(n[k]==z for k,z in q['first_full_details'].items()) and not n['prior_gates']
                and n['swept_measured_cells']==n['swept_support_cells'] and not n['swept_prior_cells'],'full details')
            focus=(a,center,obs,und,driven.copy(),n['measured_cells'],read_wire(packets['global_path'],'path',ns)[0],
                   read_wire(packets['path'],'path',ns)[0])
        if v==236:
            (xx,yy),arr=obs
            before=dict(bounds=[xx,xx+arr.shape[1]-1,yy,yy+arr.shape[0]-1],
                rows=[''.join(map(str,z)) for z in np.select([arr==0,arr==100],[1,2],default=0)[::-1]])
    plan=analyse(m,focus,frames,q,hits)
    steps=frames[:-1]
    stats=dict(metres=fsum(abs(f['next']['signed_m']) for f in steps),
        reverse=fsum(max(0,-f['next']['signed_m']) for f in steps),forward=fsum(max(0,f['next']['signed_m']) for f in steps),
        whole_out=next(f['v'] for f in frames if f['body_margin_m']>0),centre_out=next(f['v'] for f in frames if f['radius_m']>3),
        full=next(f['v'] for f in steps if not f['prefix'] and f['word']),terminal=[f['v'] for f in steps if f['goal']],
        last_prior=max(f['v'] for f in steps if f['body_prior']),last_gate_prior=max(f['v'] for f in steps if f['prior_gates']),
        motion_count=Counter(f['next']['mode'] for f in steps),state_count=Counter(f['status'] for f in steps))
    require(stats['terminal']==[234,235,236] and stats['full']==131 and stats['whole_out']==111 and
        abs(stats['metres']-q['distance_m'])+abs(stats['reverse']-q['signed_reverse_m'])<1e-7 and
        all(aligned(f['pose'],GOAL) for f in frames[233:]) and
        all(f['next']['mode']=='S' for f in steps[233:]),'milestones')
    result=dict(source=str(BASE),sha256=H,installation=commit,scope='Main launch observer CDR and original entity trajectory only.',
        goal=GOAL,metrics=stats,frames=frames,full=plan,observed_v236=before)
    write(OUT/(NAME+'.json'),result)
    print(stats,plan['global_hits'],plan['transition_later'],plan['legs'])
if __name__=='__main__':run()
