"""Sealed 20 s Indoor run only. No processes, topic subscriptions or replanning.
Replay every map, compare the actually published occupancy grids, validate every
first command and next entity pose. Fixed reference masks stop at observation 201.
"""
from collections import defaultdict,Counter
from pathlib import Path
from math import atan2,dist,fsum,hypot,isclose
from hashlib import sha256
import gzip,json
import numpy as np
from draw import WS,OUT,require
from garage_hits import CDR
from door_run import aligned,digest
from return20_read import validate_motion,sweep,read,grid,command,Mission,PRIOR,TICK,S,xyset,read_wire
from tunnel_main_run import occupancy,path
from tunnel120_run import distance
from rotation_read import touched

NAME='indoor20_return'
RUN='review02_return_indoor_20_01'
ROOT=Path('/mnt/data/scout_research_20261219')/RUN
REF=WS/'evidence/replay/display_review'
NAV=WS/'evidence/navigation/return_reader02/indoor20_check01.json'
NAV_SHA='db6145b7b5bd74d9c5beadbc890cb4879658e9873812bc00ac8b4e14ef37b300'
AUDIT,SWEEP,AFTER=(REF/(t+'_'+RUN+'.json') for t in ('audit','sweep','after'))
PINS={AUDIT:'188f5cf07e81afd757c008c4ded554d05036e07705a7e56f8ce228f3b0265de0',
    SWEEP:'ff94efac8921d7cb234997b7fecea3a67f6086043cdc4e6223edd7d08d1b75b6',
    AFTER:'ca525ac791e63bfc97d8065ac7e7acb24eeb247fdadfd09d6a55fb1bab60bbda',
    ROOT/'panels.jsonl':'fbd53dd669c4676e7bcd2619d82937580276811386f1f695e72d8775bde29b9c',
    ROOT/'release.json':'6441ebd405a28d93aee9e0b7bf2d86d02eb83b8fb047181f58ddcc2f9141f689'}
STOP=373;CUT=201
# Manual transcription of the original, SHA-bound RViz screenshots. Do not
# infer the clock from the version or use a later sensor raster as the screenshot.
VISIBLE={2:(.1,.2,.30),103:(10.2,10.3,10.40),201:(20.,20.1,20.20),333:(33.2,33.3,33.40),372:(37.1,37.2,37.30)}
OUTPUT=OUT/(NAME+'.json');PACK=OUT/(NAME+'_frames.json.gz')
def rows(p):return list(map(json.loads,p.read_bytes().splitlines()))
def save(p,d):p.write_text(json.dumps(d,ensure_ascii=False,allow_nan=False,indent=1)+'\n')
def near(x,y):return abs(x-y)<1e-7
def seal(*,ROOT=ROOT,STOP=STOP,AUDIT=AUDIT,SWEEP=SWEEP,AFTER=AFTER,PINS=PINS,
         VISIBLE=VISIBLE,RUN=RUN,scene='indoor',policy='pair_path_ticks',packet_count=5961):
    require(all(digest(p)==s for p,s in PINS.items()),'run identity')
    a,b,h=map(read,[AUDIT,SWEEP,AFTER]);release=read(ROOT/'release.json')
    require(a['name']==RUN and a['scene']==scene and a['seconds']==20 and a['trigger_version']==CUT
        and a['stop']==release['stop']=='confirmed_terminal' and a['sweep_ok'] and a['returned_and_still']
        and h['free'] and h['lock_released'] and not h['ports'] and not h['active'] and not release['remaining']
        and h['release']==PINS[ROOT/'release.json'] and not release['errors'] and release['launch']['launch_rc']==0
        and len(release['events']['codes'])==6 and set(release['events']['codes'].values())=={0}
        and not release['events']['missing'] and not release['events']['escalations'],'closure')
    require(b['ok'] and b['poses']==STOP and b['checked_stamp_range_ns']==[TICK,STOP*TICK]
        and b['trajectory_sha256']==digest(ROOT/'sim/trajectory.jsonl') and b['mesh_sha256']==digest(ROOT/'sim/gazebo_mesh.f64')
        and not b['envelope']['flagged_intervals'] and not b['ground']['missing'] and not b['ground']['height_flags']
        and all(digest(Path(p))==s for p,s in a['sha256'].items()),'audited record hashes')
    require(read(ROOT/'command.json')['args'][-3:]==['scene:='+scene,'policy:='+policy,'return_after_s:=20'],'configuration')
    frames=rows(ROOT/'sim/trajectory.jsonl');arrivals=rows(ROOT/'arrival.jsonl');panels=rows(ROOT/'panels.jsonl')
    require(len(frames)==STOP and [x['v'] for x in panels]==list(range(1,STOP)),'timeline')
    groups=defaultdict(lambda:defaultdict(list));names=set()
    for q in arrivals:
        v=q['version'];name=q['file']
        require(q['stamp_ns']==v*TICK and Path(name).name==name and name not in names,'packet identity')
        names.add(name);groups[v][q['topic']].append(q)
    require(names=={p.name for p in (ROOT/'wire').iterdir()} and len(names)==packet_count
        and Counter(t['topic'] for t in arrivals)==a['observed_messages'] and sorted(groups)==list(range(1,STOP+1)),
        'indexed raw packets')
    photos={}
    for row in read(ROOT/'milestones.json')['photos']:
        v=row['trigger'];file=ROOT/row['file'];clock=VISIBLE[v]
        require(row==read(file.with_suffix('.json')) and digest(file)==row['sha256'] and
            row['last_panel']==v and row['overlay']==panels[v-1]['text'] and f'v{v} ' in row['overlay']
            and f'{clock[0]:.1f} s' in row['overlay'] and near(clock[0],(v-1)/10) and near(clock[1],v/10),'photo binding')
        photos[v]=dict(file=str(file),sha256=row['sha256'],trigger=v,panel_version=row['last_panel'],
            elapsed_s=clock[0],area_axis_last_s=clock[1],observation_ns=v*TICK,visible_ros_clock_s=clock[2],
            requested=row['requested'],captured=row['captured'],overlay=row['overlay'])
    require(set(photos)==set(VISIBLE),'screenshots')
    return a,frames,groups,photos

def match_grid(published,code,m,origin):
    (x,y),a=published;h,w=a.shape
    sub=m[origin+x:origin+x+w,origin+y:origin+y+h]
    return int(sub.sum())==int(m.sum()) and np.array_equal(sub.T,a==code)

def ingest_packets(records,ns,ROOT=ROOT):
    buf={};feedback=[];refs={}
    for key,stream in records.items():
        refs[key]=[]
        for item in stream:
            raw=(ROOT/'wire'/item['file']).read_bytes()
            require(sha256(raw).hexdigest()==item['sha256'],'raw SHA '+item['file'])
            refs[key].append(item['sha256'])
            if key=='execution_status':feedback.append(read_wire(raw,key,ns)[0]);continue
            require(key not in buf,'duplicate topic')
            buf[key]=raw
    return buf,feedback,refs

def wire_pose(buf,v,t,feedback):
    ns=v*TICK;od=read_wire(buf['odom'],'odom',ns)[0];pose=(*od['xyz'][:2],od['yaw'])
    require(ns==t['stamp_ns'] and aligned(pose,[t['x'],t['y'],t['yaw']]) and aligned(pose,t['odom_xyyaw'])
        and all(e['sync_nav'] and aligned(pose,e['entity_xyyaw']) for e in feedback),'odometry / entity / feedback')
    if v>1:
        actual=[e for e in feedback if e.get('source_version')==v-1]
        require(len(actual)==1 and actual[0]['state']==t['state'] and
            actual[0]['path_stamp_ns']==actual[0]['nav_ack_ns']==t['source_plan_ns']==t['nav_ack_ns']==ns-TICK,
            'actual command / readback linkage v'+str(v))
    return pose

def navigation(buf,v,poses,nxt,m,driven,hit,ref):
    ns=v*TICK;pose=poses[-1]
    n=read_wire(buf['navigation_status'],'navigation_status',ns)[0]
    act=read_wire(buf['actions'],'actions',ns)[0]
    route,global_path,history=[path(buf[k],ns) for k in ('path','global_path','trajectory')]
    require(len(history)==v and all(aligned(x,y) for x,y in zip(history,poses,strict=True)),'published pose history')
    require(v==n['version']==nxt['source_version']==ref['v'] and
        ns==n['map_ns']==n['plan_ns']==n['stamp_ns']==nxt['source_plan_ns']==nxt['nav_ack_ns'] and
        n==nxt['source_status'] and act=={k:n[k] for k in ('stamp_ns','version','plan_ns','ok','word')}
        and n['ok'] and len(route)==len(n['word'])+1==n['path_poses'] and aligned(route[0],pose)
        and aligned(pose,n['measured_pose']) and aligned(pose,[ref['x'],ref['y'],ref['yaw']]),'source navigation')
    g=CDR(buf['goal'],ns);x,y,z,i,j,k,w=[g.number('d') for _ in range(7)]
    require(i==j==0. and aligned((x,y,2*atan2(k,w)),n['target']),'published goal')
    status=n['handoff'];home=status['home']
    require(aligned(home,poses[0]) and status['start_ns']==TICK and status['return_after_ns']==200*TICK and
        status['phase']==ref['phase']==('exploration' if v<CUT else 'return_home') and
        status['return_trigger_ns']==(CUT*TICK if v>=CUT else None) and
        status['switch_version']==(CUT if v>=CUT else None),'trigger time / home')
    obs,und=[occupancy(buf[k],ns) for k in ('observed','untraversed')]
    known=m.direct&~driven
    require(match_grid(obs,0,m.me&~m.veto,m.o) and match_grid(obs,100,m.veto,m.o) and match_grid(und,100,known,m.o)
        and n['direct']==int(m.direct.sum()) and n['untraversed_cells']==int(known.sum()) and
        n['veto']==int(m.veto.sum()) and n['measured_cells']==int(m.me.sum())==ref['measured_cells']
        and n['prior_cells']==len(PRIOR) and n['executed_support_cells']==len(hit)
        and n['executed_prior_cells']==sum(not m.direct[m.ix(q)] for q in hit)
        and not any(n[k] for k in ('executed_unsupported_cells','executed_hard_cells','executed_expired_prior_cells')),
        'published cell masks and measured sweep '+str(v))
    _,ds,da=command(pose,route,int(len(route)>1))
    require(dist((ds,da),(nxt['signed_m'],nxt['turn_rad']))<1e-7 and dist((ds,da),(ref['distance_m'],ref['turn_rad']))<1e-7,
        'controller next step')
    validate_motion(pose,nxt['odom_xyyaw'],ds,da)
    return n,route,global_path,ds,da

def runs(items):
    out=[]
    for i in items:
        if not out or i!=out[-1][1]+1:out.append([i,i])
        else:out[-1][1]=i
    return out

def retained(v,pose,route,n,snap,m,nextpose,ref):
    # Verified in this collection: heading=0, reverse, one cell per interval.
    # Derive the conservative closed rectangular sweep of a straight suffix
    # directly, then the two physically issued endpoint reads and their scores.
    x=round(pose[0]/S);moving=v<370
    require(aligned(pose,(x*S,0.,0.)) and n['word']=='R'*x and len(route)==x+1 and
        all(aligned(q,((x-j)*S,0.,0.)) for j,q in enumerate(route)) and aligned(route[-1],(0.,0.,0.))
        and n['at_final_goal']==(not moving) and not n['intermediate'] and n['target']==n['requested_goal']==[0.,0.,0.],
        'unchanged reverse to original exact pose')
    body={(a,b) for a in range(-12,x+13) for b in range(-9,10)}
    gate={(a+12,0) for a in range(x+1)} if moving else set()
    prior={q for q in body if not m.direct[m.ix(q)]}
    low={q for q in gate if not np.isfinite(m.scores[0][m.ix(q)])}
    require(prior<=PRIOR and low<=PRIOR and not any(m.veto[m.ix(q)] for q in body)
        and len(prior)==n['swept_prior_cells']==n['prior_sweep_marked'] and len(body)==n['swept_support_cells']
        and len(gate)==n['directional_gates'] and len(low)==n['prior_gates'] and
        all(m.scores[0][m.ix(q)]>=.5 for q in gate-low),'independent remaining route / gate prior '+str(v))
    step=sweep(pose,nextpose)
    actual_gates={(x+12,0),(x+11,0)} if moving else set()
    scores=[float(m.scores[0][m.ix(q)]) for q in sorted(actual_gates)]
    require(step<=body and actual_gates<=gate and not (step&prior or actual_gates&low) and all(t>=.50 for t in scores)
        and ref['safety']['body']==len(step) and ref['safety']['gates']==len(actual_gates) and
        ref['safety']['prior_body']==ref['safety']['prior_gates']==0 and
        near(ref['safety']['margin'],min(scores)-.5 if moving else 1.),'actual one-step gate / support')
    centre=set(touched(pose,nextpose))
    require((not moving or centre=={(x,0),(x-1,0)}) and step<=snap['direct'],'return step mask')
    fresh=step-snap['out'];strict=centre-snap['out']
    # Half a cell from each endpoint on every actual 4 cm segment.
    length=.02*len(strict) if moving else 0.
    return dict(plan_body=len(body),plan_gates=len(gate),plan_prior=sorted(prior),plan_prior_gate_xy=sorted(low),
        step_body=len(step),step_gate_scores=scores,step_reader_xy=sorted(actual_gates),
        step_prior=len(step&prior),step_prior_gates=len(actual_gates&low),whole_separate=not bool(step&snap['out']),
        centre_new_m=length,step_new_body=len(fresh),new_centre_cells=len(strict),
        direct_both=len(fresh&snap['direct']),outside_legal_prior=len(fresh-PRIOR)),body,step

def run():
    audit,trace,groups,photos=seal();frames=[];poses=[];m=Mission();driven=np.zeros_like(m.me)
    oldline=set();first={};back=set();allsteps=[];remaining={};snapshot=None
    legal=np.zeros_like(m.me);xi,yi=np.array(sorted(PRIOR)).T;legal[xi+m.o,yi+m.o]=True
    for v,t in enumerate(trace,1):
        ns=v*TICK;buf,execution,hashes=ingest_packets(groups[v],ns)
        q=wire_pose(buf,v,t,execution);prev=poses[-1] if poses else None;poses.append(q)
        if prev:validate_motion(prev,q,t['signed_m'],t['turn_rad'])
        hit=sweep(prev,q);i,j=np.array(sorted(hit)).T;driven[m.o+i,m.o+j]=True
        ht,center=grid(buf['ht'],ns,q);m.ingest(ht,center)
        f=dict(v=v,t_s=(v-1)/10,ns=ns,pose=q,measured=int(m.me.sum()),actual_body=len(hit),state=t['state'],
            raw=hashes,incoming=[t['signed_m'],t['turn_rad']],next=None,
            vehicle_clearance_m=distance(q,.465,.35)-3)
        frames.append(f)
        if v==STOP:
            require(set(buf)=={'ht','odom'} and len(execution)==1 and t['state']=='reached','unplanned final observation')
            break
        ref=audit['intervals'][v-1]
        n,route,g,ds,da=navigation(buf,v,poses,trace[v],m,driven,hit,ref)
        require(int((legal&~m.direct&~m.veto).sum())==n['handoff']['active_prior_only_cells']==ref['active_prior_only'],'legal prior')
        f.update(status=n['status'],phase=n["handoff"]["phase"],historical_ground_without_direct=int((m.me&~m.veto&~m.direct).sum()),direct=n["direct"],untraversed=n['untraversed_cells'],
            path_count=len(route),prior_at_receipt=n['executed_prior_cells'],prior_in_plan=n['swept_prior_cells'],
            prior_gates=n['prior_gates'],remaining_m=n['path_m'],active_prior_only=ref['active_prior_only'],
            next=[ds,da],at_home=n.get('at_final_goal',False))
        if v<=CUT:oldline.update(touched(prev or q,q))
        if v==CUT:
            snapshot=dict(direct=xyset(m.direct,m.o),out=xyset(driven,m.o),measured=xyset(m.me,m.o),
                prior=xyset(legal&~m.direct&~m.veto,m.o),veto=xyset(m.veto,m.o),oldline=frozenset(oldline))
            initial_route=route;initial_global=g
            require(n['connectors']==['primitives']*7 and len(g)==8 and all(any(aligned(p,z) for z in route) for p in g),
                'initial route connectivity')
        if v>=CUT:
            nxt=trace[v]['odom_xyyaw']
            rr,body,step=retained(v,q,route,n,snapshot,m,nxt,ref)
            require(all(aligned(p,z) for p,z in zip(route,initial_route[min(169,v-CUT):],strict=True)),
                'direct suffix check')
            require(not n['changes'].get('withdrawn',0) and n['ok'],'no refusal')
            f.update(return_step=rr)
            if v==CUT:trigger_body=body
            for cell in step-snapshot['out']:first.setdefault(cell,v)
            back.update(step);allsteps.append(step)
            if v in (214,228,230,244,254,268):remaining[v]=sorted(body)
        if v in photos:
            o=photos[v]['overlay']
            require(f"{f['measured']/625:.2f} m²" in o and f"未驶 {f['untraversed']/625:.2f} m²" in o and
                f"路径用 {f['prior_in_plan']} 格" in o and f"仅靠先验 {f['active_prior_only']} 格" in o,'screenshot figures')
    out=snapshot['out'];new=back-out;line={(a,0) for a in range(170)}-out
    require(back==trigger_body and new==set(first) and back<=snapshot['direct'] and
        len(out)==4659 and len(back)==3686 and len(new)==1631 and len(line)==89,'trigger and executed cell unions')
    ret=frames[CUT-1:-1]
    checklist=[f['v'] for f in ret if f['return_step']['whole_separate']]
    require(checklist==list(range(238,286)),'closed sweep disjoint interval')
    isolated=set.union(*[allsteps[v-CUT] for v in checklist])
    require(not isolated&out and isolated<=snapshot['direct'] and all(frames[v-1]['return_step']['step_prior']==0 for v in checklist),'whole-body support')
    show=lambda k:runs(f['v'] for f in ret if f['return_step'][k])
    stop=[f['v'] for f in frames[CUT:] if f['incoming']==[0.,0.]]
    require(stop==[371,372,373] and all(aligned(p,poses[0]) for p in poses[369:]) and
        all(near(f['next'][0],-.04) and not f['next'][1] for f in frames[200:369]),'169 reverse, three holds')
    new_ground=xyset(m.me,m.o)-snapshot['measured']
    by_command=[f['next'] for f in frames[:200]]
    signed=fsum(abs(z[0]) for z in by_command);returned=fsum(abs(f['next'][0]) for f in ret)
    lengths=dict(on_old_line=0.,off_line_in_sweep=0.,direct_outside_sweep=0.)
    for x in range(170):
        key=(x,0);w=.02 if x in (0,169) else .04
        cat='on_old_line' if key in oldline else ('off_line_in_sweep' if key in out else 'direct_outside_sweep')
        lengths[cat]+=w
    require(near(sum(lengths.values()),returned) and near(returned,audit['return_distance_m']) and
        near(returned+signed,audit['travel_m']) and len(new_ground)==20,'lengths / gains')
    events=dict(outside=next(f['v'] for f in frames if f['vehicle_clearance_m']>1e-7),switch=CUT,
        arrived=next(f['v'] for f in ret if f['at_home']),stationary_receipts=stop,
        confirmed=photos[372]['trigger'],final=STOP,last_new_ground=max(f['v'] for f,p in zip(frames[1:],frames) if f['measured']>p['measured']))
    require(events['outside']==103 and events['arrived']==370,'actual arrival')
    measures=dict(events=events,trigger=dict(pose=poses[200],initial_measured=frames[0]['measured'],measured=len(snapshot['measured']),
        direct=len(snapshot['direct']),undriven=len(snapshot['direct']-out),prior_only=len(snapshot['prior']),veto=len(snapshot['veto']),
        prior_area_cells=len(PRIOR),footprint=len(out),path=initial_route,global_path=initial_global),
        outbound_m=signed,return_m=returned,saved_vs_static_reversal_m=signed-returned,reverse_moves=169,static_reference_only=True,
        return_atoms=len(ret),turns=0,stationary=3,first_at_home=370,post_switch_gained_cells=len(new_ground),
        last_observation_measured=frames[-1]['measured'],outbound_prior_readbacks=runs(f['v'] for f in frames[1:201] if f['prior_at_receipt']),
        first_measurement_prior=frames[0]['prior_at_receipt'],prior_ground_in_suffix=show('plan_prior'),prior_gate_in_suffix=show('plan_prior_gate_xy'),
        prior_ground_in_issued=show('step_prior'),prior_gate_in_issued=show('step_prior_gates'),
        peak_suffix_ground=max(len(f['return_step']['plan_prior']) for f in ret),
        peak_suffix_gate=max(len(f['return_step']['plan_prior_gate_xy']) for f in ret),centre_lengths_m=lengths,
        centre_new_cells=len(line),centre_span_m=[(max(x for x,y in line)+.5)*S,(min(x for x,y in line)-.5)*S],
        centre_outside_prior_m=len(line-PRIOR)*S,whole_segment_m=fsum(abs(frames[v-1]['next'][0]) for v in checklist),
        whole_segment_intervals=runs(checklist),whole_segment_endpoints=[poses[237],poses[285]],isolated_union=len(isolated),
        full_return_body=len(back),new_body=len(new),new_body_outside_prior=len(new-PRIOR),
        first_touch_v=[min(first.values()),max(first.values())],route_change=None)
    check_peer(measures,ret)
    summary=dict(name=RUN,archive=str(ROOT),inputs={**{str(p):s for p,s in PINS.items()},**audit['sha256'],str(NAV):NAV_SHA},
        topics=audit['observed_messages'],metrics=measures,photos=photos,
        note='Observer CDR plus entity receipts. Version 373 has HT, odometry and execution only. Clock readings transcribed from original screenshots.',
        basis='4 cm closed cells. Measured sweep uses conservative half-extents 0.485/0.37 m; physical footprint 0.93 by 0.70 m. Command v -> receipt v+1.')
    sets={k:sorted(t) for k,t in snapshot.items()}
    sets.update(return_sweep=sorted(back),whole_segment=sorted(isolated),new_body=sorted(new),new_ground=sorted(new_ground),
        body_first_issue=sorted((x,y,v) for (x,y),v in first.items()),retained_suffix_geometry=remaining)
    data=dict(frames=frames,sets=sets)
    PACK.write_bytes(gzip.compress(json.dumps(data,allow_nan=False,separators=(',',':')).encode(),compresslevel=6,mtime=0))
    summary['frame_pack_sha256']=digest(PACK);save(OUTPUT,summary)
    print({k:v for k,v in measures.items() if k!='trigger'})

def check_peer(s,ret):
    require(digest(NAV)==NAV_SHA,'navigation signature')
    r=read(NAV);j=r['summary']
    require(r['archive']==RUN and r['versions']==STOP and r['returned_and_still'] and r['stationary_receipts']==[371,372,373]
        and not r['refused_versions'] and r['first_actual_command_change_from_trigger_plan'] is None and
        near(s['return_m'],r['actual']['length_m']) and near(s['outbound_m'],r['trigger']['cases']['R']['request']['length_m'])
        and near(j['whole_sweep_outside_direct_both_m'],s['whole_segment_m']) and
        j['whole_direct_both']['intervals']==s['whole_segment_intervals'] and
        j['body']['direct_both']==s['new_body'] and j['body']['direct_both_outside_prior']==s['new_body_outside_prior'] and
        near(j['strict_m']['both'],s['centre_lengths_m']['direct_outside_sweep']),'navigation comparison')
    for f,u in zip(ret,r['issued_return_intervals'],strict=True):
        q=f['return_step']
        require(f['v']==u['v']==u['receipt_v']-1 and u['authorized'] and u['whole_direct_both']==q['whole_separate'] and
            u['actual_prior_cells']==q['step_prior'] and u['actual_prior_gates']==q['step_prior_gates']
            and u['actual_body']==q['step_body'] and u['actual_gates']==len(q['step_gate_scores'])
            and u['planned_prior_cells']==len(q['plan_prior']) and u['planned_prior_gates']==len(q['plan_prior_gate_xy'])
            and near(u['strict_m'].get('both',0.),q['centre_new_m']) and u['body_outside']==q['step_new_body']
            and u['body_direct_both']==q['direct_both'] and u['body_only_outside']==q['step_new_body']-q['new_centre_cells'],
            'navigation interval '+str(f['v']))
if __name__=='__main__':run()
