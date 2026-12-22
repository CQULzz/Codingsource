"""Read-only audit of the two sealed frontier01 runs. No archived code is executed.

From scout_ws run OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/frontier_choices.py
Import audit() for the same result without writing it. All input files are local.
"""
from collections import Counter, defaultdict
from hashlib import sha256
from math import atan2, ceil, cos, dist, hypot, remainder, sin, tau
from pathlib import Path
import json
import tarfile

from ticks_run import canonical, check, digest, near, read

EV=Path(__file__).resolve().parents[2]/'evidence'
STUDY=EV/'exploration/frontier_study'
SUMMARY=EV/'sim/frontier01'
ROOT=Path('/mnt/data/scout_research_20261219/sim77/frontier01')
OUT=EV/'visual/frontier_choices.json'
NAMES=('frontier_nearest_ticks','pair_path_ticks')
N,TICK=390,100000000
TRACE='feedback/trajectory.jsonl'
V=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
   (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
TH=tuple(atan2(y,x) for x,y in V)
def world(u):return [.04*u[0],.04*u[1],TH[u[2]]]
def pose(r):return [r['x'],r['y'],r['yaw']]
def lines(p):return list(map(json.loads,p.read_bytes().splitlines()))
def wrap(a):return remainder(a,tau)
def action(r):
    d,w=r['signed_m'],r['turn_rad']
    return 'F' if d>0 else 'R' if d<0 else '+' if w>0 else '-' if w<0 else 'S'


def frozen():
    loc=read(SUMMARY/'location.json')
    stamp=read(STUDY/'checked.json')
    pre=read(EV/'sim/frontier_77/preflight.json')
    spec=read(STUDY/'study.json')
    proto=spec['protocol']
    check(loc['trial']==str(ROOT) and loc['study']==str(STUDY) and pre['ready'] and pre['identity']==stamp
          and all(loc[k]==v for k,v in stamp.items()) and pre['protocol']==proto and
          stamp['study_sha256']==digest(STUDY/'study.json')=='6dac995c9d8af844dd4c3b80131effdd482cfd69e341c3ba56e222323ee937ec'
          and stamp['install_sha256']=='77f6b1160a9cec8d8f21f7dfbcb50edf5a763f1e57e298865dd8320a61b3bf0e'
          and stamp['sources_manifest_sha256']==spec['sources_manifest_sha256']==digest(STUDY/'sources.sha256')
          and digest(STUDY/'src.tar.gz')==spec['archive_sha256'],'study identity')
    check(proto['order']==list(NAMES) and proto['entity_frames']==N and proto['tick_ns']==TICK
          and proto['horizon_ticks']==150 and proto['successor_proposals_by_policy']==[0,6]
          and proto['minimum_edge_cells']==19 and proto['max_speed_m_s']==.6 and proto['max_turn_rad_s']==1.2,
          'frozen budget')
    expected={name:sha for sha,name in (l.split(maxsplit=1) for l in (STUDY/'sources.sha256').read_text().splitlines())}
    with tarfile.open(STUDY/'src.tar.gz') as z:
        actual={m.name:sha256(z.extractfile(m).read()).hexdigest() for m in z if m.isfile()}
    check(actual==expected and len(actual)==spec['files'],'frozen files')
    return dict(identity=stamp,protocol=proto,archive_sha256=spec['archive_sha256'],verified_source_files=len(actual))


def expand(root,word):
    """Evaluate only words that were logged. No map, search, candidate generation or policy import."""
    x,y,h,g=root
    steps=[]; length=0.
    for c in word:
        check(c in 'FR+-','bad symbol')
        if c in 'FR':
            g=1 if c=='F' else -1
            dx,dy=V[h]
            x+=g*dx; y+=g*dy
            d=.04*hypot(dx,dy)
            length+=d
            count=ceil(d/.06-1e-9)
        else:
            new=(h+(1 if c=='+' else -1))%16
            count=ceil(abs(wrap(TH[new]-TH[h]))/.12-1e-9)
            h=new
        steps.append(c*count)
    return [x,y,h,g],''.join(steps)+'S',length


def rank(n,name):
    c=n['exploration_choice']
    pair=name==NAMES[1]
    a=c['route_audit'] if pair else c['traditional_audit']
    m=a['menu']
    check(c['policy']==name and a['menu_sha256']==canonical(m) and m['root']==n['grid_root']
          and n['bootstrap']==m['bootstrap']==c['bootstrap'] and not n['ingress'] and a['ingress_ticks']==0
          and len(m['ingress'])==1 and m['budget_ns']==150*TICK and len(m['ports'])<=8
          and len(m['proposed'])<=(6 if pair else 0) and m['proposal_count']>=len(m['proposed']),'menu identity')
    first=m['first']
    check(len(first)==n['exploration_candidates'],'candidate count')
    choices=[]
    for i,(end,word,margin,ticks,gain) in enumerate(first):
        actual,steps,length=expand(m['root'],word)
        check(actual==end and ticks==len(steps) and [*end[:3],None] in m['ports'],'recorded first-leg geometry')
        choices.append(dict(index=i,end=end,target=world(end),word=word,margin=margin,ticks=ticks,
                            length_m=length,predicted_cells=gain,rate=gain*10/ticks,eligible=ticks<=150 and gain>0))
    short=[r for r in choices if r['eligible']]
    def scorekey(i,nxt,cost,gain):
        row=choices[i]
        return (-gain*1.e9/(cost*TICK),row['ticks'],-row['margin'],row['end'],bool(nxt))
    singles=sorted([r['index'] for r in short],key=lambda i:scorekey(i,None,choices[i]['ticks'],choices[i]['predicted_cells']))
    rate=a['ranking']['rate_path_ticks'] if pair else a['same_menu_path_rate']
    check(rate['index']==singles[0] and rate['end']==choices[singles[0]]['end'] and
          abs(rate['score']-choices[singles[0]]['rate'])<1e-9 and not rate['next_goal'],'same-menu rate')
    first_fail=[q for q in a['failures'] if q['start']==m['root']]
    follow_fail=[q for q in a['failures'] if q['start']!=m['root']]
    check({tuple(x['goal']) for x in first_fail}|{(*q['end'][:3],None) for q in choices}==
          set(map(tuple,m['ports'])),'port coverage')
    proposals=[]; pairs_in_rank=[]
    if pair:
        ordered=a['ordered']
        check(sorted(ordered,key=lambda r:scorekey(*r[:4]))==ordered and
              [r[0] for r in ordered if r[1] is None]==singles,'pair ranking')
        for i,next_goal,ticks,gain,word in ordered:
            if next_goal is None:
                check([ticks,gain,word]==[choices[i]['ticks'],choices[i]['predicted_cells'],None],'single option')
                continue
            end,steps,length=expand(choices[i]['end'],word)
            check(end[:3]==next_goal[:3] and ticks==choices[i]['ticks']+len(steps)<=150 and
                  [i,next_goal] in m['proposed'],'combined control timing')
            pairs_in_rank.append(dict(first_index=i,next_goal=next_goal,next_pose=world(next_goal),
                    ticks=ticks,word=word,second_length_m=length,predicted_union=gain,rate=gain*10/ticks))
        for i,goal in m['proposed']:
            fail=[z for z in follow_fail if z['start']==choices[i]['end'] and z['goal']==goal]
            good=[z for z in pairs_in_rank if z['first_index']==i and z['next_goal']==goal]
            check(len(fail)+len(good)<=1,'contradictory successor')
            proposals.append(dict(first_index=i,goal=goal,target=world(goal),result=(
               'query_failed' if fail else 'verified_in_budget' if good else 'verified_over_budget'),
               failure=fail[0] if fail else None,ranked=good[0] if good else None))
        check(len(follow_fail)==sum(q['result']=='query_failed' for q in proposals) and
              n['continuation_trials']==len(proposals)==a['attempted_pairs'] and
              n['verified_continuations']==len(proposals)-len(follow_fail) and
              a['verified_in_budget']==len(pairs_in_rank) and a['routes']==len(first)+n['verified_continuations']
              and not ordered[0][1] and ordered[0][0]==c['index']==singles[0],'successor ledger')
        criterion='highest_path_union_per_control_second'
        selected=ordered[0][0]
        check(abs(c['score']-choices[selected]['rate'])<1e-9,'pair score')
        front=None
    else:
        front=a['frontiers']
        byxy={tuple(s['xy']):s for s in front['nominated']}
        check(front['min_edge_cells']==19 and all(z['small']==(z['edge_count']<19) for z in byxy.values()),
              'frontier thresholds')
        check(not m['proposed'] and not n['verified_continuations'] and not n['continuation_trials'],'baseline successor')
        for r in choices:
            i=r['index']
            r.update(unvisited=a['unvisited'][i],endpoint_predicted_cells=a['endpoint_gains'][i])
            if not n['bootstrap']:r['frontier']=byxy[tuple(r['end'][:2])]
        if n['bootstrap']:
            order=singles
            criterion='shared_bootstrap_path_rate'
        else:
            def key(i):
                r=choices[i]
                return (not r['unvisited'],r['frontier']['small'],r['ticks'],-r['margin'],r['end'])
            order=sorted(singles,key=key)
            criterion='nearest_unvisited_frontier_stop'
        selected=order[0]
        check(order==a['ordered_indices'] and criterion==a['criterion'] and
              abs(c['score']-(choices[selected]['rate'] if n['bootstrap'] else -choices[selected]['ticks']))<1e-9,
              'frontier ranking')
    best=choices[selected]
    check(selected==c['index'] and best['end']==c['end'] and n['target']==best['target'] and
          best['word']==n['word'] and c['control_ticks']==best['ticks'] and c['ns']==c['total_ns']==best['ticks']*TICK
          and c['gain']==c['predicted_union']==best['predicted_cells'] and n['successor'] is None and
          c['continuation']=='none' and c['next_goal'] is None,'first leg or successor changed')
    if n['bootstrap']:
        proof=c['bootstrap_proof']
        check(proof['approach']==best['word'] and expand(best['end'],proof['next_word'])[0]==proof['next_end']
              and expand(best['end'],proof['return_word'])[0]==proof['return_end'],'bootstrap proof geometry')
    return dict(criterion=criterion,evidence_sha256=a['evidence_sha256'],menu_sha256=a['menu_sha256'],
                first_legs=choices,root=m['root'],ports=m['ports'],first_failures=first_fail,
                selected_index=selected,selected=best,selected_score=c['score'],selected_unvisited_flag=c['unvisited'],
                selected_next_goal=c['next_goal'],reported_successor=n['successor'],continuation=c['continuation'],
                same_menu_rate_index=singles[0],same_menu_rate_target=choices[singles[0]]['target'],
                same_as_rate=selected==singles[0],single_rate_order=singles,frontiers=front,
                frontier_order=None if pair else order,bootstrap_proof=c.get('bootstrap_proof'),
                possible_proposals=m['proposal_count'],trials=len(proposals),verified=n['verified_continuations'],
                verified_in_budget=len(pairs_in_rank),proposals=proposals,ranked_pairs=pairs_in_rank,
                ordered_in_budget=a['ordered'] if pair else None)


def bind(name,study):
    home=ROOT/name
    summary=SUMMARY/name
    brief=read(summary/'brief.json')
    hashes={k:digest(home/k) for k in [*brief['hashes'],'released.json','feedback/gazebo_mesh.f64']}
    check(all(hashes[k]==d for k,d in brief['hashes'].items()) and
          all(hashes[k]==digest(summary/k) for k in ('build.json','cmd.json','released.json','result.json','sweep.json')),
          'summary hashes')
    r,s,b,cmd,result=[read(home/k) for k in ('released.json','sweep.json','build.json','cmd.json','result.json')]
    check(r['GPU_use_released'] and not r['owned_simulations_running'] and r['domain']==77 and
          len(r['process_exits'])==len(r['confirmed_pids'])==5 and all('finished cleanly' in x for x in r['process_exits'])
          and b==dict(study['identity'],policy=name) and cmd==study['protocol']['launch']+
          ['policy:='+name,'record:='+str(home/'audit.jsonl')] and result['reason']=='entity_budget'
          and result['rc']==0 and result['entity_frames_at_stop']==390 and s['ok'] and s['poses']==N and
          s['trajectory_sha256']==hashes[TRACE] and s['mesh_sha256']==hashes['feedback/gazebo_mesh.f64']
          and brief['reports']==389 and brief['entities']==390,'unsealed run '+name)
    tr=lines(home/TRACE)
    check(len(tr)==N and tr[0]['source_status'] is None and near(pose(tr[0]),[0,0,0]),'entity count or start')
    nav=[q['source_status'] for q in tr[1:]]
    maps=defaultdict(dict); ex=defaultdict(list)
    for e in lines(home/'audit.jsonl'):
        k=e['topic']; row=e.get('result',e)
        if k not in ('execution_status','navigation_status','path','goal','points','odom','ht'):continue
        v,rem=divmod(row['stamp_ns'],TICK)
        check(not rem and 1<=v<=N,'observer timestamp')
        if k=='execution_status':
            check(row['scene']=='indoor' and row['sync_nav'],'execution source')
            ex[v].append(row)
        else:
            check(v not in maps[k],'duplicate observer topic')
            maps[k][v]=row
    for k in ('navigation_status','path','goal','odom','points'):
        check(sorted(maps[k])==list(range(1,N+int(k in ('odom','points')))),k+' coverage')
    missing_ht=sorted(set(range(1,N))-maps['ht'].keys())
    check(missing_ht==([321] if name==NAMES[0] else []) and N not in maps['ht'],'unexpected HT coverage')
    receipts=[]
    for v,t in enumerate(tr,1):
        check(t['stamp_ns']==v*TICK and near(pose(t),t['odom_xyyaw']) and
              near(pose(t),[*maps['odom'][v]['xyz'][:2],maps['odom'][v]['yaw']]) and
              maps['points'][v]['points']==t['points']>0 and len(bytes.fromhex(t['cloud_sha256']))==32,
              'odometry or scan')
        if v==N:break
        n=nav[v-1]; b=tr[v]; d,w=b['signed_m'],b['turn_rad']
        check(n==maps['navigation_status'][v] and n['version']==b['source_version']==v and n['ok']
              and n['stamp_ns']==n['plan_ns']==n['map_ns']==b['nav_ack_ns']==b['source_plan_ns']==v*TICK
              and near(pose(t),n['measured_pose']) and n['path_poses']==maps['path'][v]['poses']==len(n['word'])+1
              and near(n['target'],[*maps['goal'][v]['xyz'][:2],maps['goal'][v]['yaw']])
              and abs(n['measured_cells']*.0016-n['measured_m2'])<1e-7 and n['prior_cells']==17393,
              'same-stamp permit v'+str(v))
        check(not (d and w) and abs(d)<=.0600001 and abs(w)<=.1200001 and
              near([t['x']+d*cos(t['yaw']),t['y']+d*sin(t['yaw']),t['yaw']+w],pose(b)),
              'motion response')
        q=[z for z in ex.get(v+1,()) if z.get('source_version')==v and z['path_stamp_ns']==z['nav_ack_ns']==v*TICK
           and z['state']==b['state'] and z['reason']==b['reason'] and near(z['entity_xyyaw'],pose(b))]
        check(len(q)==int(v!=389 or name!=NAMES[0]),'independent receipt v'+str(v))
        if d or w:
            check(action(b)==n['word'][0] and (not q or q[0]['waypoint']==1),'first executed symbol')
        else:
            check(not n['word'] and b['state']=='reached','non-arrival hold')
        receipts.append(bool(q))
    return dict(name=name,hashes=hashes,brief=brief,tr=tr,nav=nav,maps=maps,receipt=receipts,missing_ht=missing_ht,
                sweep=s,release=r,wall_s=result['elapsed_wall_s'])


def episode(a,v,stop):
    """A completed leg includes the final stationary acknowledgement. A partial leg ends at entity 390."""
    nav,tr=a['nav'],a['tr']
    n=nav[v-1]
    choice=rank(n,a['name'])
    plan=choice['selected']
    target=n['target']
    closed=stop<N
    steps=tr[v:stop]
    reports=nav[v-1:stop-1]
    check(n['status']=='verified' and not n['revalidated'] and n['decision_version']==v
          and all(t['decision_id']==n['decision_id'] and t['decision_version']==v and
                  t['decision_status']=='selected' and t['target']==target and t['successor'] is None and
                  t['exploration_choice']==n['exploration_choice'] and
                  (t is n or (t['revalidated'] and t['status']=='revalidated')) for t in reports),
          'target or carried decision changed')
    actual=''.join(action(t) for t in steps)
    _,predicted,length=expand(n['grid_root'],n['word'])
    check(actual==predicted[:len(steps)] and (predicted==actual)==closed,'issued geometry vs physical ticks')
    first_xy=next((r['stamp_ns']//TICK for r in steps if dist(pose(r)[:2],target[:2])<1e-7),None)
    first_pose=next((r['stamp_ns']//TICK for r in steps if near(pose(r),target)),None)
    reached=[r['stamp_ns']//TICK for r in steps if r['state']=='reached']
    outcome=nav[stop-1]['last_feedback'] if closed else None
    if closed:
        check(reached==[stop] and first_pose==stop-1 and not reports[-1]['word'] and
              outcome['decision_id']==n['decision_id'] and outcome['outcome']=='reached' and
              outcome['goal_xy']==plan['end'][:2] and outcome['version']==stop-1 and
              outcome['retry_version']==stop+1 and nav[stop-1]['decision_id']==n['decision_id']+1 and
              nav[stop-1]['decision_version']==stop and nav[stop-1]['execution']=='reached',
              'arrival or acknowledgement')
    else:
        check(not reached and first_pose is None and steps[-1]['state']=='tracking','truncated leg')
    deltas=[(dist(pose(x)[:2],pose(y)[:2]),abs(wrap(x['yaw']-y['yaw'])))
            for x,y in zip(tr[v-1:stop-1],steps,strict=True)]
    traveled=sum(x for x,_ in deltas)
    before_last=a['maps']['path'][stop-1]['length_xy_m']
    remaining=0. if closed else length-traveled
    check(abs(length-a['maps']['path'][v]['length_xy_m'])<1e-7 and
          abs(length-traveled-remaining)<1e-7 and abs(before_last-deltas[-1][0]-remaining)<1e-7,
          'unexecuted length')
    last_map=min(stop,N-1)
    counts=[r['measured_cells'] for r in nav[v-1:last_map]]
    area=(counts[0]+2*sum(counts[1:-1])+counts[-1])*8/100000
    return dict(frame=v,decision_id=n['decision_id'],bootstrap=n['bootstrap'],start_pose=pose(tr[v-1]),
                target=target,word=n['word'],rank=choice,planned_ticks=len(predicted),actual_ticks=len(steps),
                planned_length_m=length,actual_length_m=traveled,actual_rotation_rad=sum(y for _,y in deltas),
                forward_m=sum(max(0.,z['signed_m']) for z in steps),reverse_m=sum(max(0.,-z['signed_m']) for z in steps),
                commands=actual,actual_command_counts=dict(Counter(actual)),last_entity_frame=stop,
                last_pose=pose(steps[-1]),first_position_frame=first_xy,first_pose_frame=first_pose,
                reached_frame=stop if closed else None,feedback=outcome,completed=closed,
                timing_error_ticks=len(steps)-len(predicted) if closed else None,
                previously_planned_ticks_left=len(predicted)-len(steps),
                remaining_path_m=remaining,distance_to_target_m=dist(pose(steps[-1])[:2],target[:2]),
                yaw_gap_rad=abs(wrap(steps[-1]['yaw']-target[2])),last_authorized_word=reports[-1]['word'],
                last_decision_length_m=before_last,next_selection_frame=stop if closed else None,
                next_target=nav[stop-1]['target'] if closed else None,coverage_range=[v,last_map],
                measured_start_m2=counts[0]*.0016,measured_end_m2=counts[-1]*.0016,
                added_measured_cells=counts[-1]-counts[0],added_measured_m2=(counts[-1]-counts[0])*.0016,
                measured_auc_m2s=area,skipped_ht_observer_frames=[j for j in a['missing_ht'] if v<=j<=last_map],
                first_plan_prior_gates=n['prior_gates'],first_plan_scored_gates=n['scored_gates'])


def summarize(a):
    nav,tr=a['nav'],a['tr']
    starts=[q['version'] for q in nav if q['decision_version']==q['version']]
    check(starts==a['brief']['decision_versions'] and starts[0]==1 and
          [q['version'] for q in nav if not q['revalidated']]==starts,'decision starts')
    eps=[episode(a,v,w) for v,w in zip(starts,starts[1:]+[N],strict=True)]
    closed=[q for q in eps if q['completed']]
    plans=[q['rank'] for q in eps]
    counts=dict(entities=N,permits=len(nav),audit_navigation=len(a['maps']['navigation_status']),
                audit_ht=len(a['maps']['ht']),audit_ht_missing_v1_to_389=a['missing_ht'],
                independent_next_execution_status=sum(a['receipt']),selections=len(eps),confirmed_arrivals=len(closed),
                censored=len(eps)-len(closed),invalidated_or_rejected=sum(q['status'] not in ('verified','revalidated') for q in nav),
                successor_trials=sum(q['trials'] for q in plans),verified_successors=sum(q['verified'] for q in plans),
                verified_in_budget=sum(q['verified_in_budget'] for q in plans),
                selected_successors=sum(q['selected_next_goal'] is not None for q in plans),
                same_menu_single_rate_differences=[q['frame'] for q in eps if not q['rank']['same_as_rate']],
                measured_auc_m2s=sum(q['measured_auc_m2s'] for q in eps),measured_final_m2=nav[-1]['measured_m2'],
                added_measured_m2=sum(q['added_measured_m2'] for q in eps),traveled_m=sum(q['actual_length_m'] for q in eps),
                reversed_m=sum(q['reverse_m'] for q in eps),rotation_rad=sum(q['actual_rotation_rad'] for q in eps))
    check(sum(q['actual_ticks'] for q in eps)==N-1 and counts['censored']==1 and
          all(q['timing_error_ticks']==0 for q in closed) and abs(counts['traveled_m']-a['sweep']['distance_m'])<1e-7
          and abs(counts['rotation_rad']-a['sweep']['absolute_turn_rad'])<1e-7 and
          abs(counts['measured_auc_m2s']-a['brief']['whole']['measured_auc_m2s'])<1e-7 and
          abs(counts['added_measured_m2']-a['brief']['whole']['new_m2'])<1e-7,'whole-run checks')
    last=eps[-1]
    finish=dict(reason='entity_budget',entity_frame=N,stamp_ns=tr[-1]['stamp_ns'],state=tr[-1]['state'],
                entity_pose=pose(tr[-1]),next_navigation=None,ht=None,last_measured_frame=389,
                last_measured_m2=nav[-1]['measured_m2'],last_permit_version=tr[-1]['source_version'],
                independent_terminal_execution_status=a['receipt'][-1],unclosed_selection=last['frame'],
                target=last['target'],distance_to_target_m=last['distance_to_target_m'],
                remaining_path_m=last['remaining_path_m'],planned_ticks_left_including_ack=last['previously_planned_ticks_left'])
    return dict(policy=a['name'],episodes=eps,counts=counts,finish=finish,hashes=a['hashes'],wall_seconds=a['wall_s'],
                observer_gaps=[dict(frame=v,navigation_recorded=True,acknowledged_area_m2=nav[v-1]['measured_m2'],
                                   independent_ht=None) for v in a['missing_ht']])


def comparison(arms,runs):
    a,b=arms
    def snapshot(arm,v):
        n,t,f=arm['nav'][v-1],arm['tr'][v-1],arm['tr'][v]
        return dict(target=n['target'],word=n['word'],grid_root=n['grid_root'],planning_pose=n['measured_pose'],
                    measured_cells=n['measured_cells'],scored=n['scored'],entity=pose(t),odom_xyyaw=t['odom_xyyaw'],
                    cloud_sha256=t['cloud_sha256'],points=t['points'],command=[f['signed_m'],f['turn_rad']])
    first={key:None for key in snapshot(a,1)}
    for v in range(1,N):
        p,q=snapshot(a,v),snapshot(b,v)
        for key in first:
            if first[key] is None and p[key]!=q[key]:first[key]=v
    check(first['word']==first['target']==22 and first['command']==27 and
          first['entity']==first['odom_xyyaw']==first['cloud_sha256']==first['measured_cells']==28,'fork')
    common=sorted(set(q['frame'] for q in runs[NAMES[0]]['episodes'])&set(q['frame'] for q in runs[NAMES[1]]['episodes']))
    check(common==[1,22],'unexpected same-frame decisions')
    menu_checks=[]
    for i,v in enumerate(common):
        x,y=[runs[k]['episodes'][i]['rank'] for k in NAMES]
        check(x['evidence_sha256']==y['evidence_sha256'] and (x['menu_sha256']==y['menu_sha256'])==(v==1),
              'menu and evidence')
        identical=[(p['index'],q['index']) for p in x['first_legs'] for q in y['first_legs'] if
                   all(p[k]==q[k] for k in ('end','word','margin','ticks','predicted_cells'))]
        menu_checks.append(dict(frame=v,evidence_sha256=x['evidence_sha256'],same_menu=x['menu_sha256']==y['menu_sha256'],
                         common_first_indices=[list(q) for q in identical],
                         same_winner=x['selected']['end']==y['selected']['end'],
                         both_match_single_rate=x['same_as_rate'] and y['same_as_rate']))
    check(menu_checks[1]['common_first_indices']==[[0,2],[1,3]] and menu_checks[1]['both_match_single_rate'],
          'shared routes at first divergence')
    frontier,pair=[runs[k]['counts'] for k in NAMES]
    check(pair['successor_trials']==24 and pair['verified_successors']==9 and pair['verified_in_budget']==7
          and not pair['selected_successors'] and not pair['same_menu_single_rate_differences'] and
          frontier['same_menu_single_rate_differences']==[42,86,121,146],'policy totals')
    forks={str(v):{arm['name']:snapshot(arm,v) for arm in arms} for v in (1,21,22,27,28)}
    return dict(first_difference_v=first,common_decision_frames=menu_checks,common_cloud_motion_through=27,
                fork_frames=forks,area_difference_pair_minus_frontier_m2=pair['measured_final_m2']-frontier['measured_final_m2'],
                auc_difference_pair_minus_frontier_m2s=pair['measured_auc_m2s']-frontier['measured_auc_m2s'],
                finding='第22帧两组证据摘要相同。前沿组通过的两条首段都在双段组菜单中，双段胜者未列入前沿菜单。两组在各自菜单上改用单段沿途收益率仍会选中原首段。',
                limitation='两种策略的提名、排序和后继查询均不同，且每组只有一次运行。不能把覆盖差值归因于后继核验。')


def audit():
    study=frozen()
    arms=[bind(name,study) for name in NAMES]
    runs={a['name']:summarize(a) for a in arms}
    return dict(complete=True,study=study,runs=runs,comparison=comparison(arms,runs),
                scope=['只读两组独立封存记录。完整表示核验完成，两组末段均在实体帧预算耗尽时截尾。',
                       '位置为 map 系米，航向为弧度。决策帧 v 的控制结果由实体 v+1 回读。首段预算含到达后的一个静止确认步。',
                       '候选索引从 0 开始。按冻结规则复核已记录的离散动作、预算和排序。未重新生成候选、求路或复算射线。没有逐帧 HT 的原始字节。',
                       '预测数量是规划时沿途视点可见的未知格并集。实测新增按已签收的累计地面格数差计算，不能用两者相除作为预测兑现率。',
                       'bootstrap_proof 中的下一步和返程仅为校验。后继提案、通过、预算内入围及实际选中分别计数。未选中后继不构成途中撤销。',
                       '最后一次面积来自第 389 帧，积分为 v1 至 v389 的 388 个间隔。剩余路程和计划拍数来自最后一条已发路线，未外推后续观测或到达。'])


if __name__=='__main__':
    r=audit()
    OUT.write_text(json.dumps(r,ensure_ascii=False,allow_nan=False,indent=1)+'\n')
    print(OUT,r['comparison']['first_difference_v'])
