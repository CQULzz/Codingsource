"""Indoor 30 s closed-loop failure. CPU-only, no planning, no ROS.
Bind the independent capture, per-frame masks, real outgoing commands and
subsequent entity receipts. The unexecuted trigger tail remains a reference.
"""
from collections import defaultdict,Counter
from hashlib import sha256
from math import atan2,dist,fsum,hypot,pi
from pathlib import Path
import gzip,json
import numpy as np
from draw import WS,OUT,require
from garage_hits import CDR
from return_indoor20 import (wire_pose,ingest_packets,read,rows,save,digest,aligned,near,command,validate_motion,
    sweep,touched,read_wire,occupancy,match_grid,path,Mission,grid,distance,xyset,PRIOR,TICK,S,runs)
from return_tunnel20 import gates,check_read
NAME='indoor30_return'
RUN='review02_return_indoor_30_01'
ROOT=Path('/mnt/data/scout_research_20261219')/RUN
REF=WS/'evidence/replay/return30_01'
AUDIT,SWEEP,AFTER=(REF/(t+'_'+RUN+'.json') for t in ('audit','sweep','after'))
PINS={AUDIT:'cd3075f801f304e541ce186f6567b9f4947e63114ccbd148eff11c5bd4be4fde',
    SWEEP:'2c25590d8675b53e84fb19c3cce52ee2c2c991c1586baa8359822e41de10cc65',
    AFTER:'7cbf423b7d7d69d95542b4f7abbc8aef65d2486504a925258a50dbaea20ed127',
    ROOT/'release.json':'a9482a8ae54df25b657375ade2aa85e18886811094d66bfab9d4eac9979ed9e8',
    ROOT/'panels.jsonl':'4b752ee5f7888d7815a9faec6498d4f910b8589c8afec7e2a948827f580bdd33'}
CUT=301;STOP=441
VISIBLE={2:(.1,.2,.30),103:(10.2,10.3,10.40),301:(30.,30.1,30.20),380:(37.9,38.,38.10),440:(43.9,44.,44.10)}
OUTPUT=OUT/(NAME+'.json');PACK=OUT/(NAME+'_frames.json.gz')

def seal():
    require(all(digest(p)==z for p,z in PINS.items()),'approved review identity')
    a,b,h=map(read,[AUDIT,SWEEP,AFTER]);release=read(ROOT/'release.json')
    require(a['name']==RUN and a['scene']=='indoor' and a['seconds']==30 and a['trigger_version']==CUT
        and a['stop']==release['stop']=='rejected_stall' and a['sweep_ok'] and not a['returned_and_still']
        and h['free'] and h['lock_released'] and not h['ports'] and not h['active'] and not release['remaining']
        and h['release']==PINS[ROOT/'release.json'] and not release['errors'] and release['launch']['launch_rc']==0
        and len(release['events']['codes'])==6 and set(release['events']['codes'].values())=={0}
        and not release['events']['missing'] and not release['events']['escalations'],'failed motion / clean exit')
    require(b['ok'] and b['poses']==STOP and b['checked_stamp_range_ns']==[TICK,STOP*TICK]
        and b['trajectory_sha256']==digest(ROOT/'sim/trajectory.jsonl') and b['mesh_sha256']==digest(ROOT/'sim/gazebo_mesh.f64')
        and not b['envelope']['flagged_intervals'] and not b['ground']['missing'] and not b['ground']['height_flags']
        and all(digest(Path(p))==s for p,s in a['sha256'].items()),'audited hashes')
    require(read(ROOT/'command.json')['args'][-3:]==['scene:=indoor','policy:=pair_path_ticks','return_after_s:=30'],'configuration')
    trace=rows(ROOT/'sim/trajectory.jsonl');arrivals=rows(ROOT/'arrival.jsonl');panels=rows(ROOT/'panels.jsonl')
    require(len(trace)==STOP and [x['v'] for x in panels]==list(range(1,STOP)),'timeline')
    groups=defaultdict(lambda:defaultdict(list));names=set()
    for q in arrivals:
        v=q['version'];name=q['file']
        require(q['stamp_ns']==v*TICK and Path(name).name==name and name not in names,'packet identity')
        names.add(name);groups[v][q['topic']].append(q)
    require(names=={p.name for p in (ROOT/'wire').iterdir()} and len(names)==7107
        and Counter(t['topic'] for t in arrivals)==a['observed_messages'] and sorted(groups)==list(range(1,STOP+1)),
        'all CDR packets')
    photos={}
    for row in read(ROOT/'milestones.json')['photos']:
        v=row['trigger'];file=ROOT/row['file'];clock=VISIBLE[v]
        require(row==read(file.with_suffix('.json')) and digest(file)==row['sha256'] and
            row['last_panel']==v and row['overlay']==panels[v-1]['text'] and f'v{v} ' in row['overlay']
            and f'{clock[0]:.1f} s' in row['overlay'] and near(clock[0],(v-1)/10) and near(clock[1],v/10),'photo provenance')
        photos[v]=dict(file=str(file),sha256=row['sha256'],trigger=v,panel_version=row['last_panel'],
            elapsed_s=clock[0],area_axis_last_s=clock[1],observation_ns=v*TICK,visible_ros_clock_s=clock[2],
            requested=row['requested'],captured=row['captured'],overlay=row['overlay'])
    require(set(photos)==set(VISIBLE),'screen captures')
    return a,trace,groups,photos

def nav(buf,v,poses,nxt,m,driven,hit,ref):
    ns=v*TICK;pose=poses[-1]
    n=read_wire(buf['navigation_status'],'navigation_status',ns)[0];act=read_wire(buf['actions'],'actions',ns)[0]
    route,g,hist=[path(buf[k],ns) for k in ('path','global_path','trajectory')]
    require(len(hist)==v and all(aligned(x,y) for x,y in zip(hist,poses,strict=True)),'published pose history')
    require(v==n['version']==nxt['source_version']==ref['v'] and ns==n['map_ns']==n['plan_ns']==n['stamp_ns']==nxt['nav_ack_ns']==nxt['source_plan_ns']
        and n==nxt['source_status'] and act=={k:n[k] for k in ('stamp_ns','version','plan_ns','ok','word')}
        and n['ok']==bool(route)==bool(g) and len(route)==n['path_poses'] and
        aligned(pose,n['measured_pose']) and aligned(pose,[ref['x'],ref['y'],ref['yaw']]),'real navigation')
    goal=CDR(buf['goal'],ns);x,y,z,i,j,k,w=[goal.number('d') for _ in range(7)]
    require(i==j==0. and aligned((x,y,2*atan2(k,w)),n['target']),'goal')
    status=n['handoff']
    require(aligned(status['home'],poses[0]) and status['start_ns']==TICK and status['return_after_ns']==300*TICK
        and status['phase']==ref['phase']==('exploration' if v<CUT else 'return_home')
        and status['return_trigger_ns']==(CUT*TICK if v>=CUT else None)
        and status['switch_version']==(CUT if v>=CUT else None),'home and trigger')
    obs,und=[occupancy(buf[k],ns) for k in ('observed','untraversed')]
    known=m.direct&~driven
    require(match_grid(obs,0,m.me&~m.veto,m.o) and match_grid(obs,100,m.veto,m.o) and match_grid(und,100,known,m.o)
        and n['direct']==int(m.direct.sum()) and n['untraversed_cells']==int(known.sum())
        and n['veto']==int(m.veto.sum()) and n['measured_cells']==int(m.me.sum())==ref['measured_cells']
        and n['prior_cells']==len(PRIOR) and n['executed_support_cells']==len(hit)
        and n['executed_prior_cells']==sum(not m.direct[m.ix(q)] for q in hit)
        and not any(n[k] for k in ('executed_unsupported_cells','executed_hard_cells','executed_expired_prior_cells')),
        'occupancy or sweep '+str(v))
    if route:
        require(len(route)==len(n['word'])+1 and aligned(route[0],pose),'approved route')
        _,ds,da=command(pose,route,int(len(route)>1))
    else:
        require(not n['word'] and ref['safety'] is None and nxt['state']=='stopped' and nxt['reason']=='navigation_not_ready','rejected control')
        ds=da=0.
    require(dist((ds,da),(nxt['signed_m'],nxt['turn_rad']))<1e-7 and dist((ds,da),(ref['distance_m'],ref['turn_rad']))<1e-7,
        'first action vs measured')
    validate_motion(pose,nxt['odom_xyyaw'],ds,da)
    return n,route,g,ds,da

def run():
    audit,trace,groups,photos=seal();frames=[];poses=[];m=Mission();driven=np.zeros_like(m.me)
    legal=np.zeros_like(m.me);ii,jj=np.array(sorted(PRIOR)).T;legal[m.o+ii,m.o+jj]=True
    back=set();centre=set();first={};oldline=set();first_change=None;first_replan=None;static_wp=1
    plans={};shared=[];direct_new=set();fully_apart=[]
    for v,t in enumerate(trace,1):
        ns=v*TICK;buf,feedback,hashes=ingest_packets(groups[v],ns,ROOT=ROOT)
        q=wire_pose(buf,v,t,feedback);prev=poses[-1] if poses else None;poses.append(q)
        if prev:validate_motion(prev,q,t['signed_m'],t['turn_rad'])
        hit=sweep(prev,q);i,j=np.array(sorted(hit)).T;driven[m.o+i,m.o+j]=True
        ht,c=grid(buf['ht'],ns,q);m.ingest(ht,c)
        f=dict(v=v,t_s=(v-1)/10,ns=ns,pose=q,measured=int(m.me.sum()),actual_body=len(hit),state=t['state'],
            raw=hashes,incoming=[t['signed_m'],t['turn_rad']],next=None,vehicle_clearance_m=distance(q,.465,.35)-3)
        frames.append(f)
        if v==STOP:
            require(set(buf)=={'ht','odom'} and len(feedback)==1 and t['state']=='stopped','terminal read only')
            break
        ref=audit['intervals'][v-1];n,route,g,ds,da=nav(buf,v,poses,trace[v],m,driven,hit,ref)
        require(int((legal&~m.direct&~m.veto).sum())==n['handoff']['active_prior_only_cells']==ref['active_prior_only'],'legal prior')
        mode=('forward' if ds>0 else 'reverse' if ds<0 else 'left' if da>0 else 'right' if da<0 else 'rejected' if not route else 'wait')
        f.update(status=n['status'],phase=n['handoff']['phase'],direct=n['direct'],untraversed=n['untraversed_cells'],
            path_count=len(route),prior_at_receipt=n['executed_prior_cells'],prior_in_plan=n['swept_prior_cells'],
            prior_gates=n['prior_gates'],remaining_plan_m=n['path_m'] if route else None,active_prior_only=ref['active_prior_only'],
            next=[ds,da],mode=mode,changes=n['changes'],at_home=n.get('at_final_goal',False))
        if v in photos:
            o=photos[v]['overlay']
            require(f"{f['measured']/625:.2f} m²" in o and f"未驶 {f['untraversed']/625:.2f} m²" in o
                and f"路径用 {f['prior_in_plan']} 格" in o and f"仅靠先验 {f['active_prior_only']} 格" in o,'photo values')
        if v<=CUT:oldline.update(touched(prev or q,q))
        if v==CUT:
            snap=dict(direct=xyset(m.direct,m.o),out=xyset(driven,m.o),measured=xyset(m.me,m.o),
                prior=xyset(legal&~m.direct&~m.veto,m.o),veto=xyset(m.veto,m.o),oldline=frozenset(oldline))
            r0=route;g0=g;out=snap['out']
            require(len(r0)==264 and len(g0)==12 and n['connectors']==['primitives']*11 and
                all(any(aligned(p,z) for z in route) for p in g),'trigger pose set')
            gkeys=set.union(*(gates(a,b) for a,b in zip(r0,r0[1:])))
            require(len(gkeys)==n['directional_gates']==363 and near(check_read(gkeys,m)[1],n['gate_margin']),'trigger direction scores')
            initial_m=fsum(dist(a[:2],b[:2]) for a,b in zip(route,route[1:]))
            require(near(round(initial_m,5),n['path_m']) and n['swept_support_cells']==n['swept_measured_cells']==6341,'trigger plan')
        if v<CUT:continue
        require(n['target']==n['requested_goal']==[0.,0.,0.] and not n['at_final_goal'] and not n['intermediate']
            and not n['swept_prior_cells'] and not n['prior_gates'],'home / remaining prior')
        nxt=trace[v]['odom_xyyaw'];step=sweep(q,nxt);flags=set(touched(q,nxt))
        f['goal_distance_m']=hypot(*q[:2]);f['why']=n['why'];f['path_word']=n['word']
        if n['ok']:
            require(aligned(route[-1],poses[0]) and v<380,'full observed route')
            if n['status']=='verified':plans[v]=dict(route=route,global_path=g,word=n['word'],length_m=n['path_m'])
            if first_replan is None and v>CUT and n['status']=='verified':first_replan=v
            sk=gates(q,nxt);samples,margin=check_read(sk,m);a=ref['safety']
            require(len(step)==a['body'] and len(sk)==a['gates'] and near(margin,a['margin']) and
                all(m.direct[m.ix(z)] for z in step) and not a['prior_body'] and not a['prior_gates'],'real support '+str(v))
            f['readers']=samples
            if first_change is None:
                static_wp,rs,ra=command(q,r0,static_wp)
                if dist((ds,da),(rs,ra))>1e-7:
                    first_change=dict(v=v,reference=[rs,ra],issued=[ds,da],pose=q,readback=v+1)
                else:shared.append(v)
        else:
            require(v>=380 and n['status']=='no_candidate' and not route and not g and not n['word']
                and not ds and not da and aligned(nxt,q) and
                any(e.get('source_version')==v and e['state']=='stopped' for e in feedback),'no stale motion')
        for z in step-out:first.setdefault(z,v)
        if v==380:
            blocked=dict(pose=q,received=[t['signed_m'],t['turn_rad']],source=t['source_version'],
                feedback=[(it.get('source_version'),it['state']) for it in feedback],changes=n['changes'],
                stats=n['stats'],why=n['why'],status=n['status'],distance_m=hypot(*q[:2]))
            at_refusal=xyset(m.me,m.o)
        if not step&out:fully_apart.append(v)
        back.update(step);centre.update(flags)
        direct_new.update(z for z in step-out if z in snap['direct'] and m.direct[m.ix(z)])
        f.update(new_over_old_step=len(step-out),centre_outside_step=len(flags-out),issued_support=len(step))
    ret=frames[300:-1];issued=ret[:79];reject=ret[79:]
    require([z['v'] for z in reject]==list(range(380,441)) and all(z['mode']=='rejected' for z in reject)
        and all(aligned(q,poses[379]) for q in poses[379:]) and
        all(not f['incoming'][0] and not f['incoming'][1] for f in frames[380:]),'61 empty motions read back')
    require(first_change and shared==list(range(301,first_change['v'])) and first_replan==325
        and not centre-out and not fully_apart and len(out)==6988 and len(back)==1764 and len(back-out)==367,
        'actual extent / no new centre route')
    amount=lambda seq:fsum(abs(f['next'][0]) for f in seq)
    rm=amount(ret);om=amount(frames[:300]);rev=fsum(-min(f['next'][0],0) for f in ret)
    require(near(rm,audit['return_distance_m']) and near(om+rm,audit['travel_m']) and near(rev,audit['reverse_return_m']),
        'lengths')
    modes={k:runs(f['v'] for f in ret if f['mode']==k) for k in ('reverse','forward','right','left','rejected')}
    new_ground=xyset(m.me,m.o)-snap['measured']
    stats=dict(trigger=dict(v=CUT,pose=poses[300],measured=len(snap['measured']),direct=len(snap['direct']),
        undriven=len(snap['direct']-out),prior_only=len(snap['prior']),veto=len(snap['veto']),outbound_body=len(out),
        length_m=initial_m,local_poses=len(r0),global_poses=len(g0),swept_cells=6341,directional_gates=len(gkeys)),
        stop='rejected_stall',returned=False,first_verified_again=first_replan,first_different_command=first_change,
        verified_sources=list(plans),refusal=blocked,first_refusal=380,last_refusal=440,final_observation=441,
        refused_intervals=len(reject),stationary_elapsed_to_v440_s=6.,stationary_including_final_s=6.1,
        approved_intervals=len(issued),mode_spans=modes,mode_counts=Counter(f['mode'] for f in ret),
        outbound_m=om,return_m=rm,return_reverse_m=rev,return_forward_m=rm-rev,return_turn_rad=fsum(abs(f['next'][1]) for f in ret),
        return_step_prior=0,remaining_plan_used_prior=0,actual_return_sweep=len(back),body_outside=len(back-out),
        outside_body_direct_both=len(direct_new),centre_outside_cells=len(centre-out),centre_outside_m=0.,
        whole_separate_m=0.,new_since_trigger=len(new_ground),added_after_refusal=frames[-1]['measured']-len(at_refusal),
        terminal_pose=poses[-1],terminal_distance_m=hypot(*poses[-1][:2]),first_outside=next(f['v'] for f in frames if f['vehicle_clearance_m']>1e-7))
    data=dict(frames=frames,plans=plans,sets={**{k:sorted(z) for k,z in snap.items()},'return_sweep':sorted(back),
        'new_body':sorted(back-out),'new_ground':sorted(new_ground),'body_first_issue':sorted((x,y,v) for (x,y),v in first.items())})
    PACK.write_bytes(gzip.compress(json.dumps(data,allow_nan=False,separators=(',',':')).encode(),compresslevel=6,mtime=0))
    save(OUTPUT,dict(name=RUN,archive=str(ROOT),inputs={**{str(p):s for p,s in PINS.items()},**audit['sha256']},
        topics=audit['observed_messages'],metrics=stats,photos=photos,frame_pack_sha256=digest(PACK),
        scope='Frozen v301 for comparison. Original Path 301 is a proposal. Actual commands terminate before v380. v441 is receipt only. No inferred causal reader.'))
    print(stats)
if __name__=='__main__':run()
