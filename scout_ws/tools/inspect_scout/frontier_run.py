"""Independent read-only alignment of the two frontier01 Indoor runs.

From scout_ws: python3 -B tools/inspect_scout/frontier_run.py
audit() reads the two closed arms only. The CLI writes frontier_run.json.
Standard library and the pure log/word helpers in ticks_run and ticks_fork.
"""
from collections import Counter, defaultdict
from datetime import datetime
import json
from math import cos, dist, hypot, remainder, sin, tau
from pathlib import Path
import re

if __package__:
    from . import ticks_fork as fork, ticks_run as ticks
else:
    import ticks_fork as fork
    import ticks_run as ticks


ROOT = Path('/mnt/data/scout_research_20261219/sim77/frontier01')
OUT = ticks.EVIDENCE/'visual/frontier_run.json'
NAMES = ('frontier_nearest_ticks','pair_path_ticks')
N,TICK = 390,100_000_000
BUILD = dict(study_sha256='6dac995c9d8af844dd4c3b80131effdd482cfd69e341c3ba56e222323ee937ec',
             sources_manifest_sha256='609518276c3ca7641624744d0ac7e1f56138f493221bb963e7652979918e66ae',
             install_sha256='77f6b1160a9cec8d8f21f7dfbcb50edf5a763f1e57e298865dd8320a61b3bf0e',
             frame_budget=N,sim_tick_ns=TICK)
ARGS = ('ros2 launch scout_bringup exploration.launch.py scene:=indoor use_sim_time:=true '
        'domain_id:=77 rviz:=false variance_profile:=cmu terrain_profile:=flat search_profile:=baseline '
        'sim_step_period:=0.1 sim_nav_timeout:=120.0').split()
WEIGHT = '0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4'
FILES = ticks.FILES[:9]
check,digest,read,canonical,near = ticks.check,ticks.digest,ticks.read,ticks.canonical,ticks.near
NAV = ('status','ok','word','ingress','target','path_poses','path_m','version','map_ns','plan_ns',
       'decision_id','decision_version','decision_status','measured_pose','grid_root','changes','revalidated',
       'measured_m2','measured_cells','untraversed_cells','observed_cells','untraversed_m2','direct',
       'scored','veto','executed_support_cells','executed_measured_cells','executed_prior_cells',
       'executed_expired_prior_cells','executed_hard_cells','executed_unsupported_cells',
       'verified_continuations','continuation_trials')


def clean(r):
    if r is None:
        return None
    return {k:v for k,v in r.items() if k!='received_ns' and not k.endswith(('_ms','_bytes'))}


def acquisition(folder,release,track):
    log = (folder/'launch.log').read_text()
    start = re.findall(r'^\[INFO\] \[([^]]+)-\d+\]: process started with pid \[(\d+)\]',log,re.M)
    stop = re.findall(r'^\[INFO\] \[([^]]+)-\d+\]: process has finished cleanly \[pid (\d+)\]',log,re.M)
    check(len(start)==len(set(pid for _,pid in start))==len(release['process_exits'])==5 and sorted(start)==sorted(stop)
          and {k:int(pid) for k,pid in start}==release['confirmed_pids']
          and all(log.count(s)==1 for s in release['process_exits']) and release['domain']==77
          and release['owned_simulations_running']==0 and release['GPU_use_released']
          and datetime.fromisoformat(release['checked_at']).timestamp()>=track[-1]['wall_ns']/1e9,'process release')
    model,scans = ticks.launch(folder,{'assets':{'weight':WEIGHT}})
    obs,missing,_ = ticks.observers(folder)
    events = list(map(json.loads,(folder/'audit.jsonl').read_bytes().splitlines()))
    counts = Counter(e['topic'] for e in events)
    execs = defaultdict(list)
    obs['global_path'] = {}
    for e in events:
        k = e['topic']
        if k not in ('global_path','execution_status'):
            continue
        v = e.get('result',e)
        i,rem = divmod(v['stamp_ns'],TICK)
        check(not rem and 1<=i<=N,'off-clock topic '+k)
        if k=='execution_status':
            check(v['scene']=='indoor' and v['sync_nav'],'execution context')
            execs[i].append(v)
        else:
            check(v['frame']=='map' and i not in obs[k],'global path header')
            obs[k][i] = v
    missing['global_path'] = sorted(set(range(1,N))-set(obs['global_path']))
    terminal = [k for k,series in {**obs,'execution_status':execs}.items() if N in series]
    check(set(scans)==set(range(1,N)) and set(terminal)<= {'points','odom','execution_status'}
          and {'points','odom'}<=set(terminal) and not any(gap for k,gap in missing.items() if k!='ht')
          and counts['roadmap']==counts['exploration_targets']==N-1,'unexpected observation coverage')
    return model,scans,obs,execs,missing,terminal,dict(counts)


def decisions(name,nav,track):
    selected = [z for z in nav if z['version']==z['decision_version'] and z['decision_status']=='selected']
    starts = [z['version'] for z in selected]
    check(starts==[1]+[i for i,r in enumerate(track,1) if r['state']=='reached'],'selection timestamps')
    result,controls,arrivals = [],[],[]
    for j,(v,stop) in enumerate(zip(selected,starts[1:]+[N],strict=True),1):
        i = v['version']
        c = v['exploration_choice']
        a = c['traditional_audit' if name==NAMES[0] else 'route_audit']
        menu = a['menu']
        check(c['policy']==name and v['decision_id']==j and a['menu_sha256']==canonical(menu)
              and len(bytes.fromhex(a['evidence_sha256']))==32 and not a['ingress_ticks'] and not v['ingress']
              and menu['root']==v['grid_root'] and menu['budget_ns']==150*TICK and len(menu['ports'])<=8
              and len(menu['proposed'])<=6 and near(fork.world(menu['root']),v['measured_pose']),'menu and root')
        index = a['ordered_indices'][0] if name==NAMES[0] else a['ordered'][0][0]
        end,word,margin,ticks_planned,gain = menu['first'][index]
        end_check,steps = fork.leg(menu['root'],word)
        check(c['index']==index and c['end']==end==end_check and near(fork.world(end),v['target'])
              and v['word']==word and len(steps)==ticks_planned<=150 and c['ns']==ticks_planned*TICK
              and c['gain']==gain and c['next_goal'] is None and c['continuation']=='none'
              and c['total_ns']==c['ns'] and v['successor'] is None,'issued first word')
        in_budget = 0
        if name==NAMES[1]:
            ranked = [r for r in a['ordered'] if r[1] is not None]
            in_budget = len(ranked)
            check(a['ordered'][0]==[index,None,ticks_planned,gain,None]
                  and v['verified_continuations']>=a['verified_in_budget']==in_budget
                  and all(0<r[2]<=150 and [r[0],r[1]] in menu['proposed'] for r in ranked)
                  and v['continuation_trials']==a['attempted_pairs'],'candidate accounting')
        observed = track[i:stop]
        full = stop<N
        check(len(observed)==stop-i and (len(observed)==len(steps) if full else len(observed)<len(steps)),
              'completed leg or truncation')
        errors = [dist(fork.motion(r),z) for r,z in zip(observed,steps)]
        check(max(errors)<1e-8 and all(r['source_status']['decision_id']==j and
              r['source_status']['decision_version']==i and r['source_status']['target']==v['target'] for r in observed),
              'dispatched word vs physical steps')
        controls.extend(steps[:len(observed)])
        if full:
            last = observed[-1]
            next_choice = nav[stop-1]
            check(last['state']=='reached' and not any(fork.motion(last)) and near(last['odom_xyyaw'],v['target'])
                  and next_choice['last_feedback']['outcome']=='reached'
                  and next_choice['last_feedback']['decision_id']==j,'arrival receipt')
            arrivals.append(dict(frame=stop,decision_id=j,target=v['target']))
        result.append(dict(frame=i,decision_id=j,target=v['target'],word=word,menu_sha256=a['menu_sha256'],
                           evidence_sha256=a['evidence_sha256'],next_goal=c['next_goal'],continuation=c['continuation'],
                           proposals=len(menu['proposed']),trials=v['continuation_trials'],verified=v['verified_continuations'],
                           verified_in_budget=in_budget,first_legs=len(menu['first']),gain=gain,
                           control_ticks=ticks_planned,observed_steps=len(observed),
                           first_readback=i+1,last_readback=stop,reached=full,unexecuted_ticks=len(steps)-len(observed),
                           max_control_error=max(errors),last_xyyaw=observed[-1]['odom_xyyaw']))
    check(len(controls)==N-1,'unmatched controls')
    return result,arrivals,controls


def load(name):
    check(name in NAMES,'unknown arm')
    folder = ROOT/name
    hashes = {k:digest(folder/k) for k in FILES}
    cmd,build,result,sweep,release = (read(folder/k) for k in FILES[4:])
    check(build==dict(BUILD,policy=name) and cmd==ARGS+['policy:='+name,'record:='+str(folder/'audit.jsonl')]
          and result['reason']=='entity_budget' and result['rc']==0 and result['entity_frames_at_stop']==N,
          'frozen launch or budget')
    check(sweep['trajectory_sha256']==hashes[ticks.TRACE] and sweep['mesh_sha256']==hashes[ticks.MESH]==ticks.MESH_SHA
          and sweep['poses']==N and sweep['checked_stamp_range_ns']==[TICK,N*TICK] and sweep['ok']
          and not sweep['envelope']['flagged_intervals'] and not sweep['ground']['missing']
          and not sweep['ground']['height_flags'],'sweep binding')
    track = list(map(json.loads,(folder/ticks.TRACE).read_bytes().splitlines()))
    check([r['stamp_ns'] for r in track]==[i*TICK for i in range(1,N+1)]
          and all(a['wall_ns']<b['wall_ns'] for a,b in zip(track,track[1:])),'frame extent')
    model,scans,obs,execs,missing,terminal,counts = acquisition(folder,release,track)
    nav = [q['source_status'] for q in track[1:]]
    selected,arrivals,controls = decisions(name,nav,track)
    frames,cells,conflicts = [],[],[]
    path = forward = reverse = turn = pos_error = yaw_error = 0.
    for i,q in enumerate(track,1):
        tag = f'{name} v{i}'
        ns,d,a = q['stamp_ns'],q['signed_m'],q['turn_rad']
        xyh = fork.pose(q)
        od = obs['odom'][i]
        check(near(xyh,q['odom_xyyaw']) and near(xyh,[*od['xyz'][:2],od['yaw']]) and abs(od['xyz'][2]-q['z'])<1e-7
              and q['points']==obs['points'][i]['points']>0 and len(bytes.fromhex(q['cloud_sha256']))==32,
              tag+' odometry or cloud')
        previous = track[i-2] if i>1 else q
        delta = [q['x']-previous['x'],q['y']-previous['y'],remainder(q['yaw']-previous['yaw'],tau)]
        if i==1:
            check(q['source_status'] is None and q['source_version'] is None and q['state']=='idle'
                  and q['nav_ack_ns']==q['source_plan_ns']==-1 and not (d or a) and near(xyh,[0,0,0]),tag+' start')
        else:
            src = q['source_status']
            check(src['ok'] and src['version']==q['source_version']==i-1 and q['nav_ack_ns']==q['source_plan_ns']
                  ==src['map_ns']==src['plan_ns']==src['stamp_ns']==ns-TICK and not (a and d)
                  and abs(d)<=.0600001 and abs(a)<=.1200001 and src['path_poses']>0 and
                  ((bool(d or a) and src['word'] and q['state']=='tracking') or
                   (not (d or a) and not src['word'] and q['state']=='reached')),tag+' previous approval')
            pos_error = max(pos_error,dist(delta[:2],[d*cos(previous['yaw']),d*sin(previous['yaw'])]))
            yaw_error = max(yaw_error,abs(remainder(delta[2]-a,tau)))
            check(pos_error<1e-7 and yaw_error<1e-7,tag+' motion')
            path += hypot(*delta[:2])
            forward += max(d,0.)
            reverse += max(-d,0.)
            turn += abs(a)
        sequence = execs.get(i,[])
        if sequence:
            ack, = [e for e in sequence if e['path_stamp_ns']<ns and e['nav_ack_ns']<ns]
            check(ack['state']==q['state'] and ack['reason']==q['reason'] and ack.get('source_version')==q['source_version']
                  and ack['nav_ack_ns']==q['nav_ack_ns'] and ack['path_stamp_ns']==q['source_plan_ns']
                  and all(near(e['entity_xyyaw'],xyh) for e in sequence),tag+' execution observer')
        v = nav[i-1] if i<N else None
        h = clean(obs['ht'].get(i))
        scan = clean(scans.get(i))
        if v is not None:
            check(v==obs['navigation_status'][i] and v['version']==i and v['map_ns']==v['plan_ns']==v['stamp_ns']==ns
                  and near(v['measured_pose'],xyh) and v['execution']==q['state'] and v['search_profile']=='baseline'
                  and v['prior_cells']==17393 and v['decision_status']=='selected' and v['ok']
                  and v['path_poses']==len(v['word'])+1==obs['path'][i]['poses']
                  and abs(obs['path'][i]['length_xy_m']-v['path_m'])<5.1e-6
                  and near([*obs['goal'][i]['xyz'][:2],obs['goal'][i]['yaw']],v['target']),tag+' receipt or path')
            for k in ('path','global_path'):
                r = obs[k][i]
                check(near([*r['start'][:2],r['start_yaw']],xyh) and near([*r['end'][:2],r['end_yaw']],v['target']),
                      tag+' '+k+' endpoints')
            check(scan['points']==q['points'] and (h is None or (h['resolution']==.04 and h['me']==scan['measured']
                  and h['all_eight_valid']==scan['scored'] and h['direction_varies']==scan['varying']
                  and h['hard']==scan['hard'] and h['fresh']==scan['fresh'])),tag+' HT publication')
            count = v['measured_cells']
            check((not cells or count>=cells[-1]) and abs(count*.0016-v['measured_m2'])<1e-7
                  and obs['untraversed'][i]['marked_cells']==v['untraversed_cells']<=count
                  and v['executed_support_cells']==sum(v['executed_'+k+'_cells'] for k in ('measured','prior','unsupported')),
                  tag+' area or support')
            cells.append(count)
            if any(v['executed_'+k+'_cells'] for k in ('hard','unsupported','expired_prior')):
                conflicts.append(i)
        frames.append(dict(frame=i,**{k:x for k,x in q.items() if k not in ('source_status','wall_ns')},
                           **{k:v.get(k) if v else None for k in NAV},action=fork.action(d,a) if i>1 else 'scan',
                           executed_m=path,cumulative_reverse_m=reverse,delta_xyyaw=delta,
                           predicted_control=controls[i-2] if i>1 else None,execution_status=sequence or None,
                           ht_summary=h,perception_scan=scan,odom=clean(od),path=clean(obs['path'].get(i)),
                           global_path=clean(obs['global_path'].get(i)),goal=clean(obs['goal'].get(i)),
                           elevation_points=obs['elevation'][i]['points'] if i<N else None,
                           receipt_sha256=canonical(v) if v else None,has_nav=v is not None,
                           complete_tick=i<N and h is not None and bool(sequence)))
    check(abs(path-forward-reverse)<1e-7 and abs(path-sweep['distance_m'])<1e-7
          and abs(turn-sweep['absolute_turn_rad'])<1e-7 and len(cells)==N-1,'motion and integration extent')
    auc = (cells[0]+2*sum(cells[1:-1])+cells[-1])*8/100000
    totals = dict(initial_m2=cells[0]*.0016,final_m2=cells[-1]*.0016,new_m2=(cells[-1]-cells[0])*.0016,
                  measured_auc_m2s=auc,since_start_auc_m2s=auc-cells[0]*.0016*(N-2)*.1,
                  entities=N,receipts=N-1,measured_ticks=[1,N-1],motion_ticks=[2,N],integration_s=(N-2)*TICK/1e9,
                  path_m=path,reverse_m=reverse,forward_m=forward,rotation_rad=turn,reverse_fraction=reverse/path,
                  selected=len(selected),reached=len(arrivals),max_xy_error_m=pos_error,max_yaw_error_rad=yaw_error,
                  states=dict(Counter(q['state'] for q in track[1:])),actions=dict(Counter(q['action'] for q in frames[1:])),
                  elapsed_wall_s=result['elapsed_wall_s'],complete_ticks=sum(r['complete_tick'] for r in frames),
                  matched_controls=len(controls),verified_continuations=sum(r['verified'] for r in selected),
                  verified_in_budget=sum(r['verified_in_budget'] for r in selected),
                  continuation_trials=sum(r['trials'] for r in selected),
                  selected_continuations=sum(r['next_goal'] is not None for r in selected),last_xyyaw=track[-1]['odom_xyyaw'])
    check(all(digest(folder/k)==v for k,v in hashes.items()),'archive changed while reading')
    return dict(policy=name,source=str(folder),frames=frames,totals=totals,decisions=selected,arrivals=arrivals,
                input_sha256=hashes,build=build,command=cmd,result=result,release=release,perception=model,sweep=sweep,
                observer_missing_frames=missing,observer_topics_at_entity_stop=terminal,observer_counts=counts,
                missing_perception_log_frames=sorted(set(range(1,N))-set(scans)),rejected_frames=[],
                support_conflict_frames=conflicts,first_wall_ns=track[0]['wall_ns'],last_wall_ns=track[-1]['wall_ns'])


def compare(frontier,pair):
    rows = list(zip(frontier['frames'],pair['frames'],strict=True))
    check(frontier['perception']==pair['perception'] and
          datetime.fromisoformat(frontier['release']['checked_at']).timestamp()<pair['first_wall_ns']/1e9
          and all(a['frame']==b['frame'] and a['stamp_ns']==b['stamp_ns'] for a,b in rows),'serial or timing mismatch')
    stages = dict(command=('signed_m','turn_rad'),xy=('x','y'),entity=('x','y','z','yaw'),
                  approval=('source_version','nav_ack_ns','source_plan_ns'),controller=('state','reason'),
                  cloud=('cloud_sha256','points'),dispatch=('target','word','path_poses','path_m'),
                  ht=('ht_summary',),motion=('delta_xyyaw',),area=('measured_cells','measured_m2'),
                  support=('executed_prior_cells','executed_measured_cells','executed_support_cells'))
    for k in ('target','word','status','signed_m','turn_rad','action','cloud_sha256','points','state','reason',
              'odom','odom_xyyaw','execution_status','path','global_path','goal','perception_scan','elevation_points',
              'x','y','z','yaw','grid_root','changes','measured_cells','measured_m2','untraversed_cells','observed_cells',
              'scored','veto','decision_version','decision_id','ht_summary'):
        stages[k] = (k,)
    diff,counts,absent = {},{},{}
    for stage,keys in stages.items():
        valid = [(x,y) for x,y in rows if all(x[k] is not None and y[k] is not None for k in keys)]
        diff[stage] = next((x['frame'] for x,y in valid if any(x[k]!=y[k] for k in keys)),None)
        counts[stage] = len(valid)
        absent[stage] = [x['frame'] for x,y in rows if any(x[k] is None or y[k] is None for k in keys)]
    material = {
        'xy':lambda x,y:dist(x['odom_xyyaw'][:2],y['odom_xyyaw'][:2])>1e-7,
        'yaw':lambda x,y:abs(remainder(x['yaw']-y['yaw'],tau))>1e-7,
        'command':lambda x,y:dist(fork.motion(x),fork.motion(y))>1e-7,
        'motion':lambda x,y:dist(x['delta_xyyaw'],y['delta_xyyaw'])>1e-7,
    }
    first_material = {k:next((a['frame'] for a,b in rows if test(a,b)),None) for k,test in material.items()}
    prefix = min(diff[k] for k in ('command','entity','cloud','ht','perception_scan','odom','area'))-1
    same = {}
    for k in ('command','motion','entity','approval','controller','execution_status','cloud','ht','perception_scan',
              'odom','area','support'):
        keys = stages[k]
        first = 2 if k=='approval' else 1
        samples = [[{key:r[key] for key in keys} for r in arm['frames'][first-1:prefix]] for arm in (frontier,pair)]
        check(samples[0]==samples[1] and not any(first<=i<=prefix for i in absent[k]),'ambiguous common prefix '+k)
        same[k] = dict(first_frame=first,last_frame=prefix,frames=len(samples[0]),canonical_sha256=canonical(samples[0]))
    common = []
    af,bf = ({d['frame']:d for d in arm['decisions']} for arm in (frontier,pair))
    for i in sorted(set(af)&set(bf)):
        common.append(dict(frame=i,same_menu=af[i]['menu_sha256']==bf[i]['menu_sha256'],
                           same_evidence_digest=af[i]['evidence_sha256']==bf[i]['evidence_sha256'],
                           same_dispatch=af[i]['word']==bf[i]['word'] and af[i]['target']==bf[i]['target']))
    focus = {}
    for i in sorted({1,diff['dispatch']-1,diff['dispatch'],prefix,prefix+1,321,N-1,N}):
        focus[str(i)] = {name:{k:r[k] for k in ('frame','stamp_ns','source_version','odom_xyyaw','signed_m','turn_rad',
                         'state','word','target','measured_m2','cloud_sha256','points','ht_summary','has_nav')}
                         for name,r in zip(NAMES,rows[i-1])}
    return dict(first_difference_frame=diff,first_material_difference_frame=first_material,
                first_dispatch_fork=diff['dispatch'],first_different_control_source_version=diff['command']-1,
                paired_frames=counts,not_paired_frames=absent,shared_observed_prefix_frames=prefix,
                shared_prefix_digests=same,common_decisions=common,focus=focus,raw_ht_comparable=False,
                delta_pair_minus_frontier={k:pair['totals'][k]-frontier['totals'][k] for k in
                    ('measured_auc_m2s','final_m2','path_m','reverse_m','rotation_rad','elapsed_wall_s')})


def audit():
    arms = {name:load(name) for name in NAMES}
    comparison = compare(*(arms[name] for name in NAMES))
    return dict(complete=True,arms=arms,comparison=comparison,frozen=BUILD,pending={},
                scope='独立核对两轮室内仿真归档。v 帧的执行器签收从 v+1 实体回读中提取，与独立订阅逐项对照。'
                      '按已签收的首段动作串拆解 100 ms 控制，未运行规划器。末段只核已执行部分，步数含到达确认。'
                      '实测面积按回执中的累计唯一格计数乘 0.0016 m²。v1–389 梯形积分共 38.8 s，v390 只计实体与运动。'
                      '点云使用执行器记录的载荷 SHA-256 和点数。HT、里程和路径仅有摘要，无原始 CDR，'
                      '摘要相同不证明地图逐格相同。订阅缺口保留为空，发布日志独立列出。'
                      '菜单散列按归档内容重算，证据散列只比较原记录。构建依据运行清单和冻结签名，'
                      '未复查安装目录或重算场景求交。两策略候选和排序同时变化，不能归因于后继检查这一项。')


if __name__=='__main__':
    report = audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(report['comparison']['first_difference_frame'])
    for name,arm in report['arms'].items():
        print(name,arm['totals'],arm['observer_missing_frames'])
    print(OUT,digest(OUT))
