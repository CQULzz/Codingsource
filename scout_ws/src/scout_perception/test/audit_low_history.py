"""Offline classification of past low HT scores for fully observed local motions.

Uses stored GPU outputs and matched route records. No perception, search,
controller, callbacks, obstacle relaxation or new score is run or produced.
"""
from argparse import ArgumentParser
from collections import Counter
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3

import numpy as np
from scipy.ndimage import binary_erosion
from scipy.signal import fftconvolve
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from rclpy.serialization import deserialize_message
from scout_navigation import lattice as T
from scout_navigation.engine import swept_cells, world, short_turns
from scout_navigation.messages import decode_grid, xytheta, stamp_ns
from scout_navigation.motion import template, direct, name, advance, geometry, centre
from scout_navigation.prior import zone

PRIOR=zone((0.,0.),(-76,-76),(153,153))


def require(ok, label):
    if not ok:
        raise ValueError(label)


def real_path(status):
    if not status['ok']:
        return []
    s=status
    p=s['measured_pose']
    r=s['grid_root'][:3]
    options=[tuple(short_turns(a)) for a in direct(p,(*world(r),None))
             if ''.join(map(name,short_turns(a)))==s['ingress']]
    require(len(options)==1 and not s.get('terminal_word'),'ambiguous real ingress or egress')
    points=[p[:3]]
    for cmd in options[0]:
        p=advance(p,cmd)
        points.append(p[:3])
    for action in s['word'][len(s['ingress']):]:
        r=T.step(r,action)
        points.append(world(r))
    require(np.allclose(points[-1],s['planned_end'],atol=1e-8,rtol=0.),'real route terminal')
    return points


def real_inputs():
    base=Path('evidence/perception')
    recorded=list(map(json.loads,(base/'registered.jsonl').read_text().splitlines()))[1:]
    statuses={}
    for profile in ('aligned55','repair55_dds'):
        events=list(map(json.loads,Path(f'evidence/replay/{profile}.jsonl').read_text().splitlines()))
        routes=[v['result'] for v in events if v['topic']=='navigation_status']
        maps=[v for v in events if v['topic']=='ht']
        require(len(routes)==len(maps)==55,'incomplete real route audit')
        statuses[profile]=list(zip(routes,maps))
    for n,row in enumerate(recorded,1):
        with np.load(base/'registered'/f'frame_{n:04}.npz') as f:
            p={k:f[k] for k in ('ns','xy','me','ob','v','s','root_m')}
        require(row['ns']==int(p['ns']) and row['measured']==int(p['me'].sum()),'registered sequence')
        routes={}
        for profile,rows in statuses.items():
            if n<=len(rows):
                status,msg=rows[n-1]
                require(status['stamp_ns']==msg['stamp_ns']==row['ns'] and
                        np.allclose(status['measured_pose'][:3],p['root_m'],atol=1e-9,rtol=0.)
                        and all(msg[k]==int(p[k].sum()) for k in ('v','me','ob'))
                        and msg['all_eight_valid']==int((p['me']&p['v']).sum()),'recorded HT and route')
                routes[profile]=(status,real_path(status))
        yield p,routes


def sql_rows(connection,name,kind):
    sql="""SELECT data FROM messages JOIN topics ON topic_id=topics.id
           WHERE topics.name=? ORDER BY timestamp,messages.id"""
    for data, in connection.execute(sql,('/scout/'+name,)):
        yield deserialize_message(data,kind)


def indoor_inputs(run):
    file=Path('evidence/sim')/run/'observations/observations_0.db3'
    with closing(sqlite3.connect(file.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as conn:
        records=zip(sql_rows(conn,'ht',GridMap),sql_rows(conn,'path',RosPath),
                    sql_rows(conn,'navigation_status',String),strict=True)
        for n,(grid,path,msg) in enumerate(records,1):
            p=decode_grid(grid)
            s=json.loads(msg.data)
            require(stamp_ns(path.header)==s.get('plan_ns',s['stamp_ns']) and
                    p['ns']==s['stamp_ns']==n*100000000,'Indoor clock')
            require(grid.header.frame_id==path.header.frame_id=='map','frame')
            points=[xytheta(q.pose) for q in path.poses]
            yield p,{run:(s,points)}


def templates():
    for h in range(0,8,2):
        dx,dy=T.V[h]
        cells,keys,_=template(h,'F')
        reverse,back,_=template(h+8,'F')
        require(set(cells)=={(x+dx,y+dy) for x,y in reverse},'asymmetric sweep')
        readers=[keys,[(x+dx,y+dy,k,z) for x,y,k,z in back]]
        radius=max(max(abs(x),abs(y)) for x,y in cells)
        stencil=np.zeros((radius*2+1,)*2,np.float32)
        for x,y in cells:
            stencil[radius+x,radius+y]=1.
        for keys in readers:
            require(all(z==50 and (x,y) in cells for x,y,k,z in keys),'unexpected gate')
        yield h,stencil[::-1,::-1],readers,len(cells)


def shifted(a,x,y):
    return np.roll(a,(-x,-y),axis=(0,1))


def tally(counts,valid,pair,tag):
    a,b=pair
    counts[tag+'_both_pass']+=int(np.count_nonzero(valid&~a&~b))
    counts[tag+'_one_way']+=int(np.count_nonzero(valid&(a!=b)))
    counts[tag+'_both_reject']+=int(np.count_nonzero(valid&a&b))


def inspect_path(status,points,anchor,archive,any50,any65,origin,scores):
    require(len(points)==status['path_poses'],'route length')
    if len(points)<2:
        return dict(nonstationary=0,unique_gates=0,action_gate_uses=0,low_history_uses=0),[]
    word=status['word']
    require(len(word)==len(points)-1,'action sequence')
    all_keys=set()
    whole=set()
    matches=[]
    minimum_margin=1.
    tally=Counter(nonstationary=1,low_history_uses=0,unscored_current=0,current_below=0)
    for t,(a,b,c) in enumerate(zip(points,points[1:],word)):
        gates=set()
        body=swept_cells([a,b],c,gates)
        whole.update(body)
        all_keys.update(gates)
        ij=None
        for x,y,k,z in sorted(gates):
            tally['action_gate_uses']+=1
            tally['translation_uses' if z==50 else 'pivot_uses']+=1
            i,j=x-origin[0],y-origin[1]
            require(0<=i<any50.shape[1] and 0<=j<any50.shape[2],'route outside audit bounds')
            latest=archive[-1]
            a0,b0=anchor[0]-x,anchor[1]-y
            if not (0<=a0<241 and 0<=b0<241 and latest[1][a0,b0]):
                tally['unscored_current']+=1
                if (x,y) in PRIOR and centre((x,y,k,z)) in PRIOR:
                    tally['unscored_within_prior']+=1
                current_score=None
            elif latest[4 if z==50 else 5][a0,b0] & (1<<k):
                tally['current_below']+=1
                current_score=float(scores[k,a0,b0])
            else:
                current_score=float(scores[k,a0,b0])
            if current_score is not None:
                minimum_margin=min(minimum_margin,current_score-z/100.)
            if not (any50 if z==50 else any65)[k,i,j]:
                continue
            if ij is None:
                ij=np.asarray(sorted(body),dtype=int).T
            low=[]
            for frame,(position,ok,me,far,l50,l65) in enumerate(archive,1):
                x0,y0=position[0]-x,position[1]-y
                if not (0<=x0<241 and 0<=y0<241 and (l50 if z==50 else l65)[x0,y0] & (1<<k)):
                    continue
                r,s=position[:,None]-ij
                complete=bool(min(r.min(),s.min())>=0 and max(r.max(),s.max())<241 and me[r,s].all())
                low.append((frame,complete,bool(far[x0,y0])))
            require(low,'missing low event')
            group=('full' if any(v[1] for v in low) else
                   'incomplete_interior' if any(v[2] for v in low) else 'incomplete_edge_only')
            tally['low_history_uses']+=1
            tally[group]+=1
            matches.append(dict(action_index=t,action=c,gate=[x,y,k,z],group=group,
                                current_score=current_score,earliest_frame=low[0][0],last_frame=low[-1][0],
                                low_frames=len(low),full_sweep_low_frames=[v[0] for v in low if v[1]]))
    tally['unique_gates']=len(all_keys)
    if 'directional_gates' in status:
        require(len(all_keys)==status['directional_gates'],'directional gate count')
    if 'swept_support_cells' in status:
        require(len(whole)==status['swept_support_cells'],'swept cell count')
    if status.get('gate_margin') is not None and not tally['unscored_current']:
        require(abs(minimum_margin-status['gate_margin'])<1.e-7,'route margin mismatch')
        tally['minimum_margin_verified']=1
    return dict(tally),matches


def executed(trajectory,n,ns,anchor,archive,any50,any65,origin):
    a,b=trajectory[n-1:n+1]
    require(a['stamp_ns']==ns and b['stamp_ns']==ns+100000000,'movement clock')
    cmd=b['signed_m'],b['turn_rad']
    if cmd==(0.,0.):
        return Counter()
    require(b['source_plan_ns']==ns and b['nav_ack_ns']==ns,'movement authorization')
    pose=(*a['odom_xyyaw'],0)
    require(np.allclose(advance(pose,cmd)[:3],b['odom_xyyaw'],rtol=0.,atol=1.e-7),'motion mismatch')
    _,keys=geometry((0.,0.),pose,cmd)
    latest=archive[-1]
    result=Counter(motions=1,gate_uses=len(keys),past_or_current_low=0,unscored_current=0)
    for x,y,k,z in keys:
        i,j=x-origin[0],y-origin[1]
        result['past_or_current_low']+=int((any50 if z==50 else any65)[k,i,j])
        u,v=anchor-[x,y]
        require(0<=u<241 and 0<=v<241,'executed gate outside crop')
        if not latest[1][u,v]:
            result['unscored_current']+=1
            if (x,y) in PRIOR and centre((x,y,k,z)) in PRIOR:
                result['unscored_within_prior']+=1
    return result


def audit(run):
    real=run=='registered'
    records=real_inputs() if real else indoor_inputs(run)
    # Allocate only coordinates. All evidence is read in chronological order.
    if real:
        centres=[a['root_m'][:2] for a in list(map(json.loads,Path(
            'evidence/perception/registered.jsonl').read_text().splitlines()))[1:]]
    else:
        trajectory=list(map(json.loads,(Path('evidence/sim')/run/'trajectory.jsonl').read_text().splitlines()))
        centres=[a['odom_xyyaw'][:2] for a in trajectory]
    origin=np.floor(np.min(centres,axis=0)/T.S).astype(int)-155
    shape=tuple(np.ceil(np.max(centres,axis=0)/T.S).astype(int)+156-origin)
    if max(shape)>3000:
        raise ValueError('unexpected trajectory extent')
    patterns=list(templates())
    complete_history=np.zeros((4,2,*shape),bool)
    any50=np.zeros((8,*shape),bool)
    any65=np.zeros_like(any50)
    far50=np.zeros_like(any50)
    xx,yy=np.mgrid[-2:3,-2:3]
    disk=xx**2+yy**2<=4
    archive=[]
    totals=Counter()
    motions=Counter()
    routes={}
    uses={}
    matched={}
    frames=[]
    digest=sha256()
    for n,(p,paths) in enumerate(records,1):
        anchor=120+np.rint(np.asarray(p['xy'][:2])/T.S).astype(int)
        me=p['me']
        scored=me & p['v'] & ~p['ob']
        require(not (me&p['ob']).any() and np.isfinite(p['s'][:,scored]).all(),'unusable grid')
        far=binary_erosion(me,structure=disk,border_value=0)
        low50=scored[None] & (p['s']<.50)
        low65=scored[None] & (p['s']<.65)
        archive.append((anchor,scored,me,far,
                        np.packbits(low50,axis=0,bitorder='little')[0],
                        np.packbits(low65,axis=0,bitorder='little')[0]))
        for a in (np.asarray(p['ns']),anchor,me,scored,p['s'][:,scored]):
            digest.update(a.tobytes())
        i,j=anchor-origin-240
        require(i>=18 and j>=18 and i+259<=shape[0] and j+259<=shape[1],'crop bounds')
        crop=np.s_[i:i+241,j:j+241]
        complete_world=np.zeros(shape,bool)
        valid_world=np.zeros(shape,bool)
        complete_world[crop]=me[::-1,::-1]
        valid_world[crop]=scored[::-1,::-1]
        current=np.zeros_like(any50)
        current[(slice(None),*crop)]=low50[:,::-1,::-1]
        any50|=current
        any65[(slice(None),*crop)]|=low65[:,::-1,::-1]
        far50[(slice(None),*crop)]|=(low50&far[None])[:,::-1,::-1]
        c=Counter()
        for idx,(h,kernel,readers,area) in enumerate(patterns):
            # Convolution only counts observed cells in a fixed binary footprint.
            # Bound error below 1/4 count before rounding the integer result.
            support=fftconvolve(complete_world.astype(np.float32),kernel,mode='same')
            require(np.max(np.abs(support-np.rint(support)))<.25,'inexact support convolution')
            full=support>area-.5
            eligible=full.copy()
            groups={name:[] for name in ('current','all_history','edge_filtered','full_only')}
            for d,keys in enumerate(readers):
                now=np.zeros(shape,bool)
                ever=now.copy()
                interior=now.copy()
                for dx,dy,k,z in keys:
                    eligible &= shifted(valid_world,dx,dy)
                    now |= shifted(current[k],dx,dy)
                    ever |= shifted(any50[k],dx,dy)
                    interior |= shifted(far50[k],dx,dy)
                complete_history[idx,d] |= full&now
                groups['current'].append(now)
                groups['all_history'].append(ever)
                groups['edge_filtered'].append(now|complete_history[idx,d]|interior)
                groups['full_only'].append(now|complete_history[idx,d])
            c['pairs']+=int(eligible.sum())
            for tag,pair in groups.items():
                tally(c,eligible,pair,tag)
            for d in (0,1):
                negative=eligible&groups['all_history'][d]
                recovered=negative&~groups['current'][d]
                complete=complete_history[idx,d]
                interior=groups['edge_filtered'][d]&~complete
                for key,mask in [('ever_negative',negative),('recovered',recovered),
                        ('recovered_full',recovered&complete),('recovered_incomplete_interior',recovered&interior),
                        ('recovered_incomplete_edge_only',recovered&~groups['edge_filtered'][d])]:
                    c[key]+=int(mask.sum())
            clear=eligible&~groups['current'][0]&~groups['current'][1]
            for tag,pair in groups.items():
                c['both_now_one_way_'+tag]+=int((clear&(pair[0]!=pair[1])).sum())
        require(c['recovered']==sum(c[k] for k in ('recovered_full','recovered_incomplete_interior',
                                                    'recovered_incomplete_edge_only')),'nonexclusive groups')
        totals.update(c)
        for profile,(status,points) in paths.items():
            profile_counts,events=inspect_path(status,points,anchor,archive,any50,any65,origin,p['s'])
            routes.setdefault(profile,Counter()).update(profile_counts)
            uses.setdefault(profile,[]).append(dict(frame=n,**profile_counts))
            matched.setdefault(profile,[]).extend(dict(frame=n,**event) for event in events)
        if not real:
            motions.update(executed(trajectory,n,int(p['ns']),anchor,archive,any50,any65,origin))
        frames.append(dict(frame=n,stamp_ns=int(p['ns']),**c))
    if not real:
        require(len(trajectory)==len(frames)+1,'missing terminal readback')
    else:
        require(len(frames)==64,'incomplete registered series')
    return dict(source=run,frames=len(frames),ordered_observed_input_sha256=digest.hexdigest(),
         planned_profiles={key:dict(totals=dict(value),uses=uses[key],matches=matched[key])
                           for key,value in routes.items()},
         low_latch_in_production=not real,
         executed_pre_action=dict(motions) if not real else None,
         scope='Overlapping opposite forward one-step sweeps along 0/45/90/135 degrees. Current full measured support and every reader scored. Only direction scores compared. History variants are retrospective, not replans.',
         totals=dict(totals),by_frame=frames)


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('run',choices=['registered','indoor_raw01','indoor_farwire01',
                                          'indoor_farwirecmu01','indoor_explorewire01'])
    args=parser.parse_args()
    print(json.dumps(audit(args.run),indent=2,allow_nan=False))
