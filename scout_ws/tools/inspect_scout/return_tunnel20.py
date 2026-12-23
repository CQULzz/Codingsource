"""Read the signed Tunnel 20 s retry. No first-run splice, planner, GPU or ROS."""
from pathlib import Path
from math import atan2,ceil,cos,dist,floor,fsum,hypot,pi,remainder,sin,tau
from collections import Counter
import json,gzip
import numpy as np
from draw import WS,OUT,require
from return_indoor20 import (seal,ingest_packets,wire_pose,navigation,read,rows,save,
    sweep,touched,Mission,grid,validate_motion,aligned,PRIOR,TICK,CUT,S,distance,xyset,near,runs,digest)
from rotation_read import OFF

RUN='review02_return_tunnel_20_02';NAME='tunnel20_return'
ROOT=Path('/mnt/data/scout_research_20261219')/RUN
REF=WS/'evidence/replay/return20_02'
AUDIT,SWEEP,AFTER=(REF/(t+'_'+RUN+'.json') for t in ('audit','sweep','after'))
PINS={AUDIT:'d58afbf6f115ec8710e5bb3e69d94fcbb84eff75df9ed732b3aa731b7b47088c',
    SWEEP:'26147bc5746b2ccc5bac6e8133c946071a0c296b42f340b2521093987be2d2ea',
    AFTER:'2f316de12ad0283ed31be2e96e911cc0a54c88926b8add0f7bd79a491eba57bc',
    ROOT/'panels.jsonl':'39cbfb90cdf49fcd27a5656d3e8ad59734bc04f9595782688248eb57529b3ed2',
    ROOT/'release.json':'cd0b5d08d3c8969b3630334616ff41ca8d64b3646ca8a9005c34c9504c9dbcb9'}
VISIBLE={2:(.1,.2,.30),198:(19.7,19.8,19.90),201:(20.,20.1,20.20),271:(27.,27.1,27.20),310:(30.9,31.,31.10)}
STOP=311
OUTPUT=OUT/(NAME+'.json');PACK=OUT/(NAME+'_frames.json.gz')
def gates(a,b):
    angle=remainder(b[2]-a[2],tau);lo,hi=sorted((a[2],a[2]+angle))
    ll=dist(a[:2],b[:2]);z=50 if ll>1e-8 else 65
    if ll<1e-8 and abs(angle)<1e-8:return set()
    bins={k%8 for k in range(floor(lo*4/pi+.5),floor(hi*4/pi+.5)+1)}
    return {(x+OFF[k][0],y+OFF[k][1],k,z) for x,y in touched(a,b) for k in bins}
def check_read(keys,m):
    samples=[]
    for x,y,k,z in sorted(keys):
        val=m.val((x,y,k,z))
        require(val is not None and val>=z/100 and m.direct[m.ix((x,y))] and
                m.direct[m.ix((x-OFF[k][0],y-OFF[k][1]))],'real directional read')
        samples.append([x,y,k,z,val])
    margin=min((r[-1]-r[-2]/100 for r in samples),default=1.)
    return samples,margin

def run():
    audit,trace,groups,photos=seal(ROOT=ROOT,STOP=STOP,AUDIT=AUDIT,SWEEP=SWEEP,AFTER=AFTER,
        PINS=PINS,VISIBLE=VISIBLE,RUN=RUN,scene='tunnel',policy='rate_path_ticks',packet_count=4970)
    frames=[];poses=[];m=Mission();driven=np.zeros_like(m.me)
    legal=np.zeros_like(m.me);ii,jj=np.array(sorted(PRIOR)).T;legal[m.o+ii,m.o+jj]=True
    oldline=set();first={};back=set();centre=set();allsteps=[];sections=[];plan_hits=[]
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
            require(set(buf)=={'ht','odom'} and len(feedback)==1 and t['state']=='reached','final readback only')
            break
        ref=audit['intervals'][v-1]
        n,route,g,ds,da=navigation(buf,v,poses,trace[v],m,driven,hit,ref)
        require(int((legal&~m.direct&~m.veto).sum())==n['handoff']['active_prior_only_cells']==ref['active_prior_only'],'prior')
        f.update(status=n['status'],phase=n['handoff']['phase'],historical_ground_without_direct=int((m.me&~m.veto&~m.direct).sum()),
            direct=n['direct'],untraversed=n['untraversed_cells'],path_count=len(route),prior_at_receipt=n['executed_prior_cells'],
            prior_in_plan=n['swept_prior_cells'],prior_gates=n['prior_gates'],remaining_m=n['path_m'],
            active_prior_only=ref['active_prior_only'],next=[ds,da],at_home=n.get('at_final_goal',False))
        if v<=CUT:oldline.update(touched(prev or q,q))
        if v==CUT:
            snap=dict(direct=xyset(m.direct,m.o),out=xyset(driven,m.o),measured=xyset(m.me,m.o),
                prior=xyset(legal&~m.direct&~m.veto,m.o),veto=xyset(m.veto,m.o),oldline=frozenset(oldline))
            r0=route;g0=g;out=snap['out']
            require(len(r0)==103 and len(g0)==5 and n['connectors']==['primitives']*4 and
                n['word']=='R'*4+'++'+'F'*96 and all(any(aligned(p,z) for z in route) for p in g),'trigger route')
            trigger_gates=set.union(*(gates(a,b) for a,b in zip(route,route[1:])))
            require(len(trigger_gates)==n['directional_gates']==112 and
                near(check_read(trigger_gates,m)[1],n['gate_margin']),'initial 112 checks')
            plan_body=n['swept_support_cells'];require(plan_body==n['swept_measured_cells']==2531,'reported planned union')
        if v in photos:
            o=photos[v]['overlay']
            require(f"{f['measured']/625:.2f} m²" in o and f"未驶 {f['untraversed']/625:.2f} m²" in o
                and f"路径用 {f['prior_in_plan']} 格" in o and f"仅靠先验 {f['active_prior_only']} 格" in o,'photo values')
        if v<CUT:continue
        require(n['ok'] and not n['intermediate'] and n['target']==n['requested_goal']==[0.,0.,0.]
            and n['at_final_goal']==(v>=308) and not n['swept_prior_cells'] and not n['prior_gates']
            and not n['changes'].get('withdrawn',0) and n['swept_support_cells']==n['swept_measured_cells'],
            'complete return suffix')
        # During a physical turn the current pose replaces the beginning of the original
        # suffix. The untouched poses must still follow in original order.
        require(len(route)<=len(r0) and all(aligned(a,b) for a,b in zip(route[1:],r0[len(r0)-len(route)+1:],strict=True)),
            'tail replaced')
        if len(plan_hits)<len(r0) and aligned(q,r0[len(plan_hits)]):plan_hits.append(v)
        if len(route)>1:
            remaining_keys=set.union(*(gates(a,b) for a,b in zip(route,route[1:])))
            require(len(remaining_keys)==n['directional_gates'] and near(check_read(remaining_keys,m)[1],n['gate_margin']),
                'published route readers '+str(v))
        nxt=trace[v]['odom_xyyaw'];step=sweep(q,nxt);checks=gates(q,nxt)
        samples,margin=check_read(checks,m);safety=ref['safety']
        require(len(step)==safety['body'] and len(checks)==safety['gates'] and near(margin,safety['margin'])
            and all(m.direct[m.ix(z)] for z in step) and step<=snap['direct'] and not safety['prior_body']
            and not safety['prior_gates'],'independent actual support '+str(v))
        cells=set(touched(q,nxt));centre.update(cells)
        # Centre-to-centre moves here have equal half-length in their two endpoint cells.
        # A diagonal's corner contacts add zero length.
        ends=[(round(u[0]/S),round(u[1]/S)) for u in (q,nxt)]
        if ds:
            require(set(ends)<=cells and max(abs(a-b) for a,b in zip(*ends))==1,'one cell translation')
            for xy in ends:sections.append((xy,abs(ds)*.5))
        strict=fsum(abs(ds)*.5 for z in ends if z not in out)
        for z in step-out:first.setdefault(z,v)
        back.update(step);allsteps.append(step)
        f['return_step']=dict(plan_body=n['swept_support_cells'],plan_gates=n['directional_gates'],
            plan_prior=[],plan_prior_gate_xy=[],step_body=len(step),step_gate_details=samples,step_prior=0,
            step_prior_gates=0,whole_separate=not bool(step&out),centre_new_m=strict,step_new_body=len(step-out),
            new_centre_cells=len(cells-out),direct_both=len(step-out),outside_legal_prior=len(step-out-PRIOR))
    ret=frames[CUT-1:-1];new=back-out;line=centre-out
    require(len(plan_hits)==103 and plan_hits[-1]==308 and len(new)==1503 and len(line)==69 and
        len(out)==4629 and len(back)==2524 and back<=snap['direct'],'ordered route and measured union')
    issued=[f['v'] for f in ret if f['return_step']['whole_separate']]
    require(issued==list(range(248,283)),'separate intervals')
    isolated=set.union(*[allsteps[v-CUT] for v in issued])
    stop=[f['v'] for f in frames[CUT:] if f['incoming']==[0.,0.]]
    require(stop==[309,310,311] and all(aligned(p,poses[0]) for p in poses[307:]),'three stopped receipts')
    new_ground=xyset(m.me,m.o)-snap['measured']
    lengths=dict(on_old_line=0.,off_line_in_sweep=0.,direct_outside_sweep=0.)
    for z,ln in sections:lengths['on_old_line' if z in oldline else ('off_line_in_sweep' if z in out else 'direct_outside_sweep')]+=ln
    signed=fsum(abs(f['next'][0]) for f in frames[:200]);returned=fsum(abs(f['next'][0]) for f in ret)
    reverse=fsum(-min(f['next'][0],0) for f in ret);turn=fsum(abs(f['next'][1]) for f in ret)
    require(near(sum(lengths.values()),returned) and near(returned,audit['return_distance_m']) and
        near(reverse,audit['reverse_return_m']) and near(turn,audit['return_turn_rad']) and
        near(returned+signed,audit['travel_m']) and len(new_ground)==1724,'actual metres and area')
    events=dict(outside=next(f['v'] for f in frames if f['vehicle_clearance_m']>1e-7),switch=CUT,
        arrived=next(f['v'] for f in ret if f['at_home']),stationary_receipts=stop,confirmed=photos[310]['trigger'],
        final=STOP,last_new_ground=max(f['v'] for f,p in zip(frames[1:],frames) if f['measured']>p['measured']))
    require(events['outside']==198 and events['arrived']==308,'body out and first arrival')
    stats=dict(events=events,trigger=dict(pose=poses[200],initial_measured=frames[0]['measured'],measured=len(snap['measured']),
        direct=len(snap['direct']),undriven=len(snap['direct']-out),prior_only=len(snap['prior']),veto=len(snap['veto']),
        prior_area_cells=len(PRIOR),footprint=len(out),path=r0,global_path=g0,reported_plan_body=plan_body),
        outbound_m=signed,return_m=returned,reverse_m=reverse,forward_m=returned-reverse,turn_rad=turn,
        saved_vs_static_reversal_m=signed-returned,static_reference_only=True,route_poses_read_back_v=plan_hits,
        reverse_moves=sum(f['next'][0]<0 for f in ret),turns=sum(f['next'][1]!=0 for f in ret),
        return_atoms=len(ret),stationary=3,first_at_home=308,post_switch_gained_cells=len(new_ground),
        last_observation_measured=frames[-1]['measured'],outbound_prior_readbacks=runs(f['v'] for f in frames[1:201] if f['prior_at_receipt']),
        first_measurement_prior=frames[0]['prior_at_receipt'],prior_ground_in_suffix=[],prior_gate_in_suffix=[],
        prior_ground_in_issued=[],prior_gate_in_issued=[],peak_suffix_ground=0,peak_suffix_gate=0,
        centre_lengths_m=lengths,centre_new_cells=len(line),centre_span_m=[(min(x for x,y in line)-.5)*S,(max(x for x,y in line)+.5)*S],
        centre_outside_prior_m=fsum(l for z,l in sections if z not in out and z not in PRIOR),
        whole_segment_m=fsum(abs(frames[v-1]['next'][0]) for v in issued),whole_segment_intervals=runs(issued),
        whole_segment_endpoints=[poses[247],poses[282]],isolated_union=len(isolated),full_return_body=len(back),
        new_body=len(new),new_body_outside_prior=len(new-PRIOR),first_touch_v=[min(first.values()),max(first.values())],route_change=None)
    data=dict(frames=frames,sets={**{k:sorted(t) for k,t in snap.items()},'return_sweep':sorted(back),
        'whole_segment':sorted(isolated),'new_body':sorted(new),'new_ground':sorted(new_ground),
        'body_first_issue':sorted((x,y,v) for (x,y),v in first.items())})
    PACK.write_bytes(gzip.compress(json.dumps(data,allow_nan=False,separators=(',',':')).encode(),compresslevel=6,mtime=0))
    save(OUTPUT,dict(name=RUN,archive=str(ROOT),inputs={**{str(p):s for p,s in PINS.items()},**audit['sha256']},
        topics=audit['observed_messages'],metrics=stats,photos=photos,frame_pack_sha256=digest(PACK),
        note='Second, sealed attempt only. v311 has HT, odometry and execution only. Clocks transcribed from original PNGs.',
        basis='4 cm closed cells. Sweep half-extents 0.485/0.37 m; physical dimensions 0.93 by 0.70 m. Source v -> receipt v+1.'))
    print({k:v for k,v in stats.items() if k not in ('trigger','route_poses_read_back_v')})
if __name__=='__main__':run()
