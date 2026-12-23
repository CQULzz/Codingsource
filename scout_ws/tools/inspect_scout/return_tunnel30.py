"""Sealed Tunnel 30_01 only. No ROS, simulation, live imports or replanning.
Every remaining route is read from the original version, and compared with the
actual one-step authorization and next receipt. No post-trigger map backfill.
"""
from collections import Counter,defaultdict
from functools import lru_cache
from math import dist,fsum,hypot,pi
from pathlib import Path
import gzip,json
import numpy as np
from draw import WS,OUT,require
from return_indoor20 import (ingest_packets,wire_pose,read,rows,save,digest,near,aligned,command,
    sweep,touched,Mission,grid,validate_motion,PRIOR,TICK,S,distance,xyset,runs)
from return_indoor30 import nav
from return_tunnel20 import gates,check_read
from third_rotation_read import swept
from rotation_read import OFF

NAME='tunnel30_return';RUN='review02_return_tunnel_30_01';CUT=301;STOP=516
ROOT=Path('/mnt/data/scout_research_20261219')/RUN
REF=WS/'evidence/replay/return30_01'
AUDIT,SWEEP,AFTER=(REF/(t+'_'+RUN+'.json') for t in ('audit','sweep','after'))
PINS={AUDIT:'87a497f06ea9a61afe4ccf6d29fd525dad7bb918cc2d45e4250da8e4f508027f',
      SWEEP:'09ab8634b228024455dca19ea10adcd28b1e3606f1921c726faf5f920e16804e',
      AFTER:'5b99a3d0e0497fcf95028e573c11f95282b8692cec49eb43954bc3925d66bc6c',
      ROOT/'panels.jsonl':'a7b0c88fc4cd8e31a810875f4881f179d9878ae30b7c4e5211b36479688b346d',
      ROOT/'release.json':'ea52a3c78acefad192bb8fb58c0832b75847d4313a6addb764543839c04e2826'}
# The figure reviewer read all three clocks independently from these SHA-bound PNGs.
VISIBLE={2:(.1,.2,.30),198:(19.7,19.8,19.90),301:(30.,30.1,30.20),471:(47.,47.1,47.20),515:(51.4,51.5,51.60)}
OUTPUT=OUT/(NAME+'.json');PACK=OUT/(NAME+'_frames.json.gz')

def seal():
    require(all(digest(p)==h for p,h in PINS.items()),'archived release identity')
    a,b,h=map(read,(AUDIT,SWEEP,AFTER));r=read(ROOT/'release.json')
    require(a['name']==RUN and a['scene']=='tunnel' and a['seconds']==30 and a['trigger_version']==CUT
        and a['stop']==r['stop']==r['observed_stop']=='confirmed_terminal' and a['sweep_ok'] and a['returned_and_still']
        and h['free'] and h['lock_released'] and not h['ports'] and not h['active'] and not r['remaining']
        and h['release']==PINS[ROOT/'release.json'] and not r['errors'] and r['launch']['launch_rc']==0
        and r['clean_shutdown'] and not r['primary_failure'] and len(r['events']['codes'])==6
        and set(r['events']['codes'].values())=={0} and not r['events']['missing'] and not r['events']['escalations'],'closure')
    require(b['ok'] and b['poses']==STOP and b['checked_stamp_range_ns']==[TICK,STOP*TICK]
        and b['trajectory_sha256']==digest(ROOT/'sim/trajectory.jsonl') and b['mesh_sha256']==digest(ROOT/'sim/gazebo_mesh.f64')
        and not b['envelope']['flagged_intervals'] and not b['ground']['missing'] and not b['ground']['height_flags']
        and all(digest(Path(p))==sig for p,sig in a['sha256'].items()),'archived evidence chain')
    require(read(ROOT/'command.json')['args'][-3:]==['scene:=tunnel','policy:=rate_path_ticks','return_after_s:=30'],'configuration')
    trace=rows(ROOT/'sim/trajectory.jsonl');records=rows(ROOT/'arrival.jsonl');panels=rows(ROOT/'panels.jsonl')
    require(len(trace)==STOP and [q['v'] for q in panels]==list(range(1,STOP)) and
        a['executed_intervals']==len(a['intervals'])==STOP-1,'continuous sequence')
    groups=defaultdict(lambda:defaultdict(list));names=set()
    for item in records:
        v=item['version'];name=item['file']
        require(item['stamp_ns']==v*TICK and Path(name).name==name and name not in names,'packet identity')
        names.add(name);groups[v][item['topic']].append(item)
    require(names=={p.name for p in (ROOT/'wire').iterdir()} and len(names)==8251
        and Counter(t['topic'] for t in records)==a['observed_messages'] and sorted(groups)==list(range(1,STOP+1)),
        'all raw packets')
    photos={}
    for row in read(ROOT/'milestones.json')['photos']:
        v=row['trigger'];file=ROOT/row['file'];clock=VISIBLE[v]
        require(row==read(file.with_suffix('.json')) and digest(file)==row['sha256'] and
            row['last_panel']==v and row['overlay']==panels[v-1]['text'] and f'v{v} ' in row['overlay']
            and f'{clock[0]:.1f} s' in row['overlay'] and near(clock[0],(v-1)/10) and near(clock[1],v/10),'photo binding')
        photos[v]=dict(file=str(file),sha256=row['sha256'],trigger=v,panel_version=row['last_panel'],
            elapsed_s=clock[0],area_axis_last_s=clock[1],observation_ns=v*TICK,visible_ros_clock_s=clock[2],
            requested=row['requested'],captured=row['captured'],overlay=row['overlay'])
    require(set(photos)==set(VISIBLE) and not a['photo_errors'],'screenshots')
    return a,trace,groups,photos

@lru_cache(None)
def atom(a,b):
    # Original path turns can be larger than a controller tick. Do not use
    # the issued-tick limit to approximate their planned conservative union.
    return swept(a,b),gates(a,b)

def remaining(route,n,m,v):
    body=set();keys=set()
    for a,b in zip(route,route[1:]):
        hit,gate=atom(tuple(a),tuple(b));body.update(hit);keys.update(gate)
    if len(route)==1:body.update(sweep(route[0],route[0]))
    require(len(body)==n['swept_support_cells'] and len(keys)==n['directional_gates'],
        f'v{v} original route sweep {len(body)}/{n["swept_support_cells"]} gate {len(keys)}/{n["directional_gates"]}')
    pp={q for q in body if not m.direct[m.ix(q)]}
    require(pp<=PRIOR and not any(m.veto[m.ix(q)] for q in body) and
            len(pp)==n['swept_prior_cells']==n['prior_sweep_marked'] and
            len(body-pp)==n['swept_measured_cells'],'suffix support '+str(v))
    pg=[];margin=1.
    for key in sorted(keys):
        x,y,k,z=key;d=OFF[k];score=m.val(key);xy=(x,y)
        for u in (xy,(x-d[0],y-d[1])):
            require((m.direct[m.ix(u)] or u in PRIOR) and not m.veto[m.ix(u)],'unsupported direction reference')
        if score is None:
            require(xy in PRIOR,'missing non-prior read');pg.append(key);margin=0.
        else:
            require(score>=z/100,'approved below gate');margin=min(margin,score-z/100)
    require(len(pg)==n['prior_gates'] and len(keys)-len(pg)==n['scored_gates'] and
            ((not keys and n['gate_margin'] is None) or (keys and near(margin,n['gate_margin']))),
            f'v{v} direction prior {len(pg)}/{n["prior_gates"]}, margin {margin}/{n["gate_margin"]}')
    return body,keys,pp,pg

def run():
    audit,trace,groups,photos=seal();frames=[];poses=[];m=Mission();driven=np.zeros_like(m.me)
    legal=np.zeros_like(m.me);ii,jj=np.array(sorted(PRIOR)).T;legal[m.o+ii,m.o+jj]=True
    back=set();centre=set();first={};oldline=set();plans={};sections=[];plan_hits=[];allsteps=[]
    wp=1;prior_bodies=set();prior_reads=set()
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
            require(set(buf)=={'ht','odom'} and len(feedback)==1 and t['state']=='reached','final receipt only')
            break
        ref=audit['intervals'][v-1];n,route,g,ds,da=nav(buf,v,poses,trace[v],m,driven,hit,ref)
        require(int((legal&~m.direct&~m.veto).sum())==n['handoff']['active_prior_only_cells']==ref['active_prior_only']
            and n['status']==ref['status'] and n['ok'] and n['handoff']['initial_measured_cells']==frames[0]['measured'],'issued prior and status')
        mode=('forward' if ds>0 else 'reverse' if ds<0 else 'left' if da>0 else 'right' if da<0 else 'wait')
        f.update(status=n['status'],phase=n['handoff']['phase'],direct=n['direct'],untraversed=n['untraversed_cells'],
            path_count=len(route),prior_at_receipt=n['executed_prior_cells'],prior_in_plan=n['swept_prior_cells'],
            prior_gates=n['prior_gates'],remaining_plan_m=n['path_m'],active_prior_only=ref['active_prior_only'],
            next=[ds,da],mode=mode,changes=n['changes'],at_home=n.get('at_final_goal',False))
        if v in photos:
            o=photos[v]['overlay']
            require(f"{f['measured']/625:.2f} m²" in o and f"未驶 {f['untraversed']/625:.2f} m²" in o
                and f"路径用 {f['prior_in_plan']} 格" in o and f"仅靠先验 {f['active_prior_only']} 格" in o,'photo values')
        if v<=CUT:oldline.update(touched(prev or q,q))
        if v<CUT:continue
        if v==CUT:
            snap=dict(direct=xyset(m.direct,m.o),out=xyset(driven,m.o),measured=xyset(m.me,m.o),
                prior=xyset(legal&~m.direct&~m.veto,m.o),veto=xyset(m.veto,m.o),oldline=frozenset(oldline))
            r0=route;g0=g;out=snap['out'];word=n['word']
            initial_m=fsum(dist(a[:2],b[:2]) for a,b in zip(r0,r0[1:]))
            require(len(r0)==193 and len(g0)==9 and n['connectors']==['primitives']*8 and
                all(any(aligned(p,z) for z in route) for p in g) and near(round(initial_m,5),n['path_m']) and
                word=='F'*16+'--'+'F'*24+'++'+'F'*120+'--'+'F'*24+'++','trigger route')
            plans[v]=dict(route=route,global_path=g,word=word,length_m=n['path_m'])
        require(n['target']==n['requested_goal']==[0.,0.,0.] and not n['intermediate']
            and n['at_final_goal']==(v>=513) and aligned(route[-1],poses[0]) and
            n['status']==('verified' if v==301 else 'revalidated' if v<=513 else 'at_goal') and
            not n['changes'].get('withdrawn',0),'home and status '+str(v))
        offset=len(r0)-len(route)
        require(offset>=0 and all(aligned(a,b) for a,b in zip(route[1:],r0[offset+1:],strict=True)) and
                n['word']==word[offset:],'original path suffix '+str(v))
        if len(plan_hits)<len(r0) and aligned(q,r0[len(plan_hits)]):plan_hits.append(v)
        wp,rs,ra=command(q,r0,wp)
        require(dist((ds,da),(rs,ra))<1e-7,'first command vs frozen v301')
        body,keys,pp,pg=remaining(route,n,m,v)
        if v==CUT:
            trigger_body=body;trigger_keys=keys
            require(len(body)==4992 and len(keys)==292 and not pp and not pg,'v301 support')
        prior_bodies.update(pp);prior_reads.update(pg)
        nxt=trace[v]['odom_xyyaw'];step=sweep(q,nxt);checks=gates(q,nxt)
        samples,margin=check_read(checks,m);safety=ref['safety']
        require(len(step)==safety['body'] and len(checks)==safety['gates'] and near(margin,safety['margin'])
            and all(m.direct[m.ix(z)] for z in step) and not safety['prior_body'] and not safety['prior_gates'],
            'independent actual support '+str(v))
        cells=set(touched(q,nxt));centre.update(cells)
        # Every translation is between adjacent world grid centres. A diagonal
        # touches two corner cells with zero length, split the remainder 50/50.
        ends=[(round(u[0]/S),round(u[1]/S)) for u in (q,nxt)]
        if ds:
            require(set(ends)<=cells and max(abs(a-b) for a,b in zip(*ends))==1 and
                all(dist([i*S,j*S],z[:2])<1.e-7 for (i,j),z in zip(ends,(q,nxt))),'one-cell translation')
            for xy in ends:sections.append((xy,abs(ds)*.5))
        strict=fsum(abs(ds)*.5 for z in ends if z not in out)
        for z in step-out:first.setdefault(z,v)
        back.update(step);allsteps.append(step)
        f.update(goal_distance_m=hypot(*q[:2]),why=n['why'],path_word=n['word'],readers=samples,
            new_over_old_step=len(step-out),centre_outside_step=len(cells-out),issued_support=len(step))
        f['return_step']=dict(plan_body=len(body),plan_gates=len(keys),plan_prior=sorted(pp),plan_prior_gate_xy=[it[:2] for it in pg],
            plan_prior_gate_keys=pg,step_body=len(step),step_gate_details=samples,step_prior=0,step_prior_gates=0,
            whole_separate=not bool(step&out),centre_new_m=strict,step_new_body=len(step-out),new_centre_cells=len(cells-out),
            direct_both=len((step-out)&snap['direct']),outside_legal_prior=len(step-out-PRIOR))
    ret=frames[CUT-1:-1];new=back-out;line=centre-out
    require(len(plan_hits)==193 and plan_hits[-1]==513 and new==set(first) and back<=snap['direct'],'ordered route and trigger support')
    issued=[f['v'] for f in ret if f['return_step']['whole_separate']]
    isolated=set().union(*(allsteps[v-CUT] for v in issued))
    require(not isolated&out and isolated<=new,'whole sweep disjointness')
    stop=[f['v'] for f in frames[CUT:] if f['incoming']==[0.,0.]]
    require(stop==[514,515,516] and all(aligned(p,poses[0]) for p in poses[512:]) and
            near(hypot(*poses[505][:2]),0.) and near(poses[505][2],-pi/4),'position, yaw and three stopped receipts')
    new_ground=xyset(m.me,m.o)-snap['measured']
    lengths=dict(on_old_line=0.,off_line_in_sweep=0.,direct_outside_sweep=0.)
    for z,ln in sections:lengths['on_old_line' if z in oldline else ('off_line_in_sweep' if z in out else 'direct_outside_sweep')]+=ln
    amount=lambda seq:fsum(abs(f['next'][0]) for f in seq)
    outbound=amount(frames[:CUT-1]);returned=amount(ret)
    reverse=fsum(-min(f['next'][0],0) for f in ret);turn=fsum(abs(f['next'][1]) for f in ret)
    require(near(sum(lengths.values()),returned) and near(returned,audit['return_distance_m']) and near(returned,initial_m)
        and near(reverse,audit['reverse_return_m']) and near(turn,audit['return_turn_rad']) and
        near(returned+outbound,audit['travel_m']) and len(new_ground)==158,'actual metres and area')
    events=dict(outside=next(f['v'] for f in frames if f['vehicle_clearance_m']>1e-7),switch=CUT,
        xy_arrived=next(f['v'] for f in ret if f['goal_distance_m']<1e-7),arrived=next(f['v'] for f in ret if f['at_home']),
        stationary_receipts=stop,confirmed=photos[515]['trigger'],final=STOP,
        last_new_ground=max(f['v'] for f,b in zip(frames[1:],frames) if f['measured']>b['measured']))
    require(events['outside']==198 and events['arrived']==513 and events['xy_arrived']==506,'body out and first arrival')
    spans=runs(issued);segments=[[poses[u-1],poses[v]] for u,v in spans]
    modes={k:runs(f['v'] for f in ret if f['mode']==k) for k in ('reverse','forward','right','left','wait')}
    prior_s=runs(f['v'] for f in ret if f['prior_in_plan']);prior_g=runs(f['v'] for f in ret if f['prior_gates'])
    require(prior_s==[[335,383]] and prior_g==[[314,401]],'remaining route prior windows')
    stats=dict(trigger=dict(v=CUT,pose=poses[300],initial_measured=frames[0]['measured'],measured=len(snap['measured']),
        direct=len(snap['direct']),undriven=len(snap['direct']-out),prior_only=len(snap['prior']),veto=len(snap['veto']),
        outbound_body=len(out),length_m=initial_m,local_poses=len(r0),global_poses=len(g0),swept_cells=len(trigger_body),
        directional_gates=len(trigger_keys),prior_area_cells=len(PRIOR)),events=events,first_outside=events['outside'],
        stop='confirmed_terminal',returned=True,verified_sources=list(plans),first_different_command=None,
        approved_intervals=len(ret),refused_intervals=0,mode_spans=modes,mode_counts=Counter(f['mode'] for f in ret),
        outbound_m=outbound,return_m=returned,return_reverse_m=reverse,return_forward_m=returned-reverse,return_turn_rad=turn,
        saved_vs_static_reversal_m=outbound-returned,static_reference_only=True,route_poses_read_back_v=plan_hits,
        return_step_prior=0,remaining_plan_used_prior=len([f for f in ret if f['prior_gates'] or f['prior_in_plan']]),
        prior_ground_in_suffix=prior_s,prior_gate_in_suffix=prior_g,prior_ground_in_issued=[],prior_gate_in_issued=[],
        peak_suffix_ground=max(f['prior_in_plan'] for f in ret),peak_suffix_gate=max(f['prior_gates'] for f in ret),
        peak_ground_v=runs(f['v'] for f in ret if f['prior_in_plan']==18),peak_gate_v=runs(f['v'] for f in ret if f['prior_gates']==33),
        trigger_and_issue_direct=True,outbound_prior_readbacks=runs(f['v'] for f in frames[1:CUT] if f['prior_at_receipt']),
        first_measurement_prior=frames[0]['prior_at_receipt'],actual_return_sweep=len(back),body_outside=len(new),
        outside_body_direct_both=len(new&snap['direct']),new_body_outside_prior=len(new-PRIOR),centre_lengths_m=lengths,
        centre_outside_cells=len(line),centre_outside_m=lengths['direct_outside_sweep'],
        centre_outside_prior_m=fsum(l for z,l in sections if z not in out and z not in PRIOR),
        whole_separate_m=fsum(abs(frames[v-1]['next'][0]) for v in issued),whole_segment_intervals=spans,
        whole_segment_endpoints=segments[0] if len(spans)==1 else segments,isolated_union=len(isolated),
        new_since_trigger=len(new_ground),last_observation_measured=frames[-1]['measured'],terminal_pose=poses[-1],
        terminal_distance_m=hypot(*poses[-1][:2]),final_observation=STOP)
    data=dict(frames=frames,plans=plans,sets={**{k:sorted(z) for k,z in snap.items()},'return_sweep':sorted(back),
        'new_body':sorted(new),'new_ground':sorted(new_ground),'whole_segment':sorted(isolated),'trigger_body':sorted(trigger_body),
        'plan_only_prior_cells':sorted(prior_bodies),'plan_prior_gate_keys':sorted(prior_reads),
        'body_first_issue':sorted((x,y,v) for (x,y),v in first.items())})
    PACK.write_bytes(gzip.compress(json.dumps(data,allow_nan=False,separators=(',',':')).encode(),compresslevel=6,mtime=0))
    save(OUTPUT,dict(name=RUN,archive=str(ROOT),inputs={**{str(p):s for p,s in PINS.items()},**audit['sha256']},
        topics=audit['observed_messages'],metrics=stats,photos=photos,frame_pack_sha256=digest(PACK),
        scope='Sealed Tunnel 30_01 only. Observed masks stop at v301. Receipt v+1 follows source v; v516 has no new plan. All prior-only suffix counts concern that version, never a backfill from later HT.',
        basis='World cells 4 cm, conservative half length 0.485 m, half width 0.37 m. Physical 0.93 by 0.70 m. Commands and captures compared with original CDR.'))
    print({k:v for k,v in stats.items() if k!='route_poses_read_back_v'})
if __name__=='__main__':run()
