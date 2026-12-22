"""Independent, read-only checks on the two sealed indoor runs. No ROS, planning or inference.

From scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/sensor_actions.py
audit() returns the report without writing it. The CLI exports only the JSON report.
"""
from collections import Counter, defaultdict
from hashlib import sha256
from math import atan2, cos, dist, hypot, pi, remainder, sin, tau
from pathlib import Path
from zipfile import ZipFile
import json
import tarfile

from door_run import TICK, GOAL, WORD, POSE, COMMAND, aligned, canonical_sha, digest, require as check
from door_hubs import grid
from ingress_wire import CDR

WS=Path(__file__).resolve().parents[2]
BASE=WS/'evidence/sim/indoor_door_probe01'
TEST=Path('/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01')
OUT=WS/'evidence/visual/sensor_actions.json'
REPLAY=WS/'evidence/navigation/probe01_first_steps.json'
EXEC='src/scout_sim/scripts/execute_path.py'
CTRL_SHA='2cb33d8cdae48c2853ade24d07d4cdcca00842f5810604f9bd91ba8693a189ef'
def read(p):return json.loads(p.read_bytes())
def lines(p):return [json.loads(v) for v in p.read_bytes().splitlines()]
def pick(obj,keys):return {k:obj.get(k) for k in keys}
def pose(t):return [t['x'],t['y'],t['yaw']]
def wrap(angle):return remainder(angle,tau)
def code(d,w):return 'F' if d>0 else 'R' if d<0 else '+' if w>0 else '-' if w<0 else 'S'


def archive(root):
    meta=read(root/'history.json')
    release=read(root/'released.json')
    for name,val in meta['sha256'].items():
        check(digest(root/name)==val,'changed input '+name)
    check(release['owned_simulations_running']==0 and release['GPU_use_released'] and
          len(release['process_exits'])==len(release['confirmed_pids'])==5 and
          all('finished cleanly' in z for z in release['process_exits']),'simulation not closed')
    src=read(root/'sources.json')
    check(src[EXEC]==CTRL_SHA,'executor mismatch')
    with tarfile.open(root/'navigation_src.tar.gz','r:gz') as tar:
        for k in ('terrain','motion','lattice','engine','probe')+(('observation',) if root==TEST else ()):
            name=f'src/scout_navigation/scout_navigation/{k}.py'
            check(sha256(tar.extractfile(name).read()).hexdigest()==src[name],'source binding '+name)
    entity=lines(root/'trajectory.jsonl')
    permits=[q['result'] for q in lines(root/'receipts.jsonl')]
    steps=lines(root/'step_sha.jsonl')
    messages=defaultdict(dict)
    ex=defaultdict(list)
    for e in lines(root/'audit.jsonl'):
        topic=e['topic']; q=e.get('result',e)
        if topic=='execution_status':
            check(q['scene']=='indoor' and q['sync_nav'],'foreign status')
            ex[q['stamp_ns']].append(q)
        elif topic in ('ht','odom','points','path','navigation_status','global_path'):
            check(q['stamp_ns'] not in messages[topic],'duplicate '+topic)
            messages[topic][q['stamp_ns']]=q
    pairs=read(root/'rejection_cdr.json')
    n=len(permits)
    stamps=[v*TICK for v in range(1,n+1)]
    result=read(root/'result.json')
    check(n==(783 if root==TEST else 946) and meta['continuous_pairs']==meta['reports']==meta['receipt_count']==n
          and len(entity)==len(steps)==n+1==meta['entities'] and meta['unacknowledged_entity_ns']==[(n+1)*TICK]
          and meta['all_reports_replayable'] and not meta['archive_loss'] and not meta['conflicting_receipt_ns']
          and not meta['motion_without_matching_approval_ns'] and result['actual_navigation_reports']==n
          and result['goal_xyyaw']==GOAL and result['rc']==0,'closure')
    check(pairs['count']==pairs['total_pairs']==n and pairs['sha256']==meta['sha256']['rejection_cdr.zip']
          and sorted(map(int,pairs['frames']))==stamps and pairs['tick_ns']==TICK,'HT index')
    for k in ('ht','odom','points','path','navigation_status','global_path'):
        check(sorted(messages[k])==stamps+([(n+1)*TICK] if k in ('odom','points') else []),'coverage '+k)
    for i,(t,step) in enumerate(zip(entity,steps,strict=True)):
        ts=(i+1)*TICK
        act=pick(t,COMMAND)
        check(t['stamp_ns']==ts and aligned(pose(t),t['odom_xyyaw']) and
              aligned(pose(t),[*messages['odom'][ts]['xyz'][:2],messages['odom'][ts]['yaw']]) and
              t['points']==messages['points'][ts]['points'] and not(t['signed_m'] and t['turn_rad']),'entity or odom')
        if i:
            nav=permits[i-1]
            act.update(pick(nav,WORD))
            check(nav==messages['navigation_status'][i*TICK]==t['source_status'] and
                  nav['version']==t['source_version']==i and
                  nav['stamp_ns']==nav['map_ns']==nav['plan_ns']==t['source_plan_ns']==t['nav_ack_ns']==i*TICK
                  and nav['requested_goal']==nav['final_goal']==GOAL and aligned(nav['measured_pose'],pose(entity[i-1])),
                  'source or timestamp mismatch v'+str(i))
        check(step['stamp_ns']==ts and step['cloud_sha256']==t['cloud_sha256'] and
              step['action']==act and step['action_sha256']==canonical_sha(act) and
              step['pose_sha256']==canonical_sha(pick(t,POSE)),'ledger v'+str(i+1))
    return dict(root=root,n=n,entity=entity,permits=permits,msg=messages,ex=ex,meta=meta,
                result=result,pairs=pairs,src=src,cmd=read(root/'cmd.json'))


def decode_path(raw,stamp):
    c=CDR(raw)
    c.header(stamp)
    count,=c.unpack('I')
    check(count<=len(raw)//64,'Path length')
    points=[]
    for _ in range(count):
        c.header(stamp)
        x,y,z,qx,qy,qz,qw=c.floats(7)
        check(abs(qx)+abs(qy)<1e-12 and abs(hypot(qz,qw)-1)<1e-12,'nonplanar Path')
        points.append([x,y,z,wrap(2*atan2(qz,qw))])
    c.finish()
    return points


def wire_data(a):
    root=a['root']
    if root!=TEST:
        return {},dict(raw_path_available=False,scope='旧组只保存路径摘要、动作串与执行选点，无完整 Path CDR。')
    index=read(root/'wire_index.json')
    meta=read(root/'wire.json')
    review=read(root/'wire_review.json')
    n=a['n']
    check(digest(root/'wire.zip')==meta['sha256']==review['wire_zip_sha256'] and
          digest(root/'wire_index.json')==review['index_sha256'] and len(index)==n
          and meta['archived_messages']==2*n and meta['incomplete']==[(n+1)*TICK]
          and not meta['dropped'] and not meta['pair_errors'],'wire closure')
    paths={}; files=set(); hashes={}; size=0
    with ZipFile(root/'wire.zip') as z:
        for v,nav in enumerate(a['permits'],1):
            ts=v*TICK
            hashes[v]={}
            for k in ('path','navigation_status'):
                rec=index[str(ts)][k]
                name=rec['name']
                raw=z.read(name)
                check(name not in files and name.endswith('/'+k+'.cdr') and sha256(raw).hexdigest()==rec['sha256'],
                      'wire sample '+name)
                files.add(name); size+=len(raw); hashes[v][k]=rec['sha256']
                if k=='navigation_status':
                    c=CDR(raw); text=c.string(); c.finish()
                    check(sha256(text.encode()).hexdigest()==rec['utf8_sha256'] and json.loads(text)==nav,
                          'wire permit conflict')
                    continue
                path=decode_path(raw,ts)
                p=a['msg']['path'][ts]
                check(len(path)==p['poses']==rec['poses']==nav['path_poses'] and
                      len(path)==(len(nav['word'])+1 if nav['ok'] else 0),'Path vs word v'+str(v))
                if path:
                    check(path[0][:3]==p['start'] and path[-1][:3]==p['end'] and
                          abs(wrap(path[0][3]-p['start_yaw']))<1e-10 and abs(wrap(path[-1][3]-p['end_yaw']))<1e-10 and
                          aligned([*path[0][:2],path[0][3]],nav['measured_pose']) and
                          aligned([*path[-1][:2],path[-1][3]],nav['planned_end']),'Path endpoints')
                    length=sum(dist(u[:2],w[:2]) for u,w in zip(path,path[1:]))
                    check(abs(length-p['length_xy_m'])<1e-9 and abs(length-nav['path_m'])<5.1e-6,'path length')
                    for x,y,c0 in zip(path,path[1:],nav['word']):
                        d=dist(x[:2],y[:2]); w=wrap(y[3]-x[3])
                        if c0 in 'FR':
                            ds=d if c0=='F' else -d
                            check(abs(w)<1e-8 and dist([x[0]+ds*cos(x[3]),x[1]+ds*sin(x[3])],y[:2])<1e-8,
                                  'Path translation')
                        else:
                            check(c0 in '+-' and d<1e-8 and (abs(w)<1e-12 or (w>0)==(c0=='+')),'Path turn')
                paths[v]=path
        for topic in ('odom','ht'):
            rec=a['pairs']['frames'][str(n*TICK)]['/scout/'+topic]
            key=f'last/{n*TICK}/{topic}.cdr'
            check(sha256(z.read(key)).hexdigest()==rec['sha256'],'tail pair')
            files.add(key)
        check(len(files)==len(z.namelist()) and set(z.namelist())==files and size==meta['bytes_uncompressed_commands'],
              'wire archive contents')
    return paths,dict(raw_path_available=True,zip_sha256=meta['sha256'],index_sha256=review['index_sha256'],
                      decoded_paths=n,decoded_statuses=n,poses=sum(map(len,paths.values())),empty_paths=sum(not p for p in paths.values()),
                      keyframes=[dict(frame=v,stamp_ns=v*TICK,path_xyz_yaw=paths[v],sha256=hashes[v])
                                 for v in range(719,n+1)])


def recheck_selection(path,state,word,cmd,selected):
    """Compute scalar waypoint tests on the received Path. Never import or run the controller."""
    x,y,h=state
    initial=int(len(path)>1 and dist((x,y),path[0][:2])<1e-5 and abs(wrap(h-path[0][3]))<1e-5)
    check(initial==1,'unexpected starting waypoint')
    tests=[]
    for j in range(initial,len(path)):
        tx,ty,_,yaw=path[j]
        gap=hypot(tx-x,ty-y)
        turn=wrap(yaw-h)
        skip=gap<=1e-5 and abs(turn)<1e-6
        tests.append(dict(waypoint=j,symbol=word[j-1],xy_gap_m=gap,target_yaw_delta_rad=turn,skip=skip))
        if skip: continue
        d=w=0.
        if gap>1e-5:
            bearing=atan2(ty-y,tx-x)
            reverse=cos(yaw-bearing)<0
            turn=wrap(bearing-h+(pi if reverse else 0.))
            if abs(turn)<1e-6:d=(-1 if reverse else 1)*min(.06,gap)
        if not d:w=min(.12,max(-.12,turn))
        check(j==selected and abs(d-cmd[0])<1e-10 and abs(w-cmd[1])<1e-10,'control mismatch')
        return tests
    raise ValueError('empty selection on moving frame')


def frames(a,paths):
    out=[]
    for v,nav in enumerate(a['permits'],1):
        t=v*TICK
        before,after=a['entity'][v-1:v+1]
        p,q=pose(before),pose(after)
        d,w=after['signed_m'],after['turn_rad']
        symbol=code(d,w)
        actual=[q[0]-p[0],q[1]-p[1],wrap(q[2]-p[2])]
        check(aligned([p[0]+d*cos(p[2]),p[1]+d*sin(p[2]),p[2]+w],q),'entity mismatch')
        status=[z for z in a['ex'].get(t+TICK,[]) if z.get('source_version')==v and
                z['nav_ack_ns']==z['path_stamp_ns']==t and z['state']==after['state'] and z['reason']==after['reason']]
        check(len(status)==int(v<a['n']) and (not status or aligned(status[0]['entity_xyyaw'],q)),'execution receipt v'+str(v))
        path=a['msg']['path'][t]
        active=bool(d or w)
        check(active==nav['ok'] and active==bool(nav['word']) and path['poses']==nav['path_poses']
              and not nav['at_final_goal'] and not nav['executed_unsupported_cells'] and not nav['executed_hard_cells'],
              'motion approval v'+str(v))
        point=status[0]['waypoint'] if active else None
        tests=None
        if active:
            check(1<=point<=len(nav['word']) and nav['word'][point-1]==symbol and after['state']=='tracking'
                  and aligned([*path['start'][:2],path['start_yaw']],p)
                  and aligned([*path['end'][:2],path['end_yaw']],nav['planned_end']),'motion selection v'+str(v))
            if paths:
                tests=recheck_selection(paths[v],before['odom_xyyaw'],nav['word'],(d,w),point)
        else:
            check(not nav['path_poses'] and not nav['planned_end'] and p==q and after['state']=='stopped',
                  'rejected motion')
        x=pick(nav,('status','ok','prefix_source','intermediate_target','revalidated','word','ingress','path_poses',
                    'path_m','planned_end','remaining_goal_m','directional_gates','prior_gates','gate_margin',
                    'swept_measured_cells','swept_prior_cells','measured_cells','scored','grid_root'))
        x.update(frame=v,stamp_ns=t,pose=p,ht_sha256=a['pairs']['frames'][str(t)]['/scout/ht']['sha256'],
                 length_xy_m=path.get('length_xy_m',0.),execution=dict(frame=v+1,stamp_ns=t+TICK,
                 source_version=after['source_version'],nav_ack_ns=after['nav_ack_ns'],path_stamp_ns=after['source_plan_ns'],
                 state=after['state'],reason=after['reason'],execution_status_recorded=bool(status),
                 selected_index=point,selected_symbol=nav['word'][point-1] if active else None,tests=tests,
                 command=symbol,command_signed_m=d,command_turn_rad=w,actual_pose=q,
                 actual_delta_xyyaw=actual,actual_xy_m=hypot(*actual[:2]),actual_yaw_rad=actual[2]))
        out.append(x)
    return out


def event_rows(a,f):
    starts=[x['frame'] for x in f if not x['revalidated']]
    rows=[]
    for v,stop in zip(starts,starts[1:]+[a['n']+1]):
        nav=a['permits'][v-1]
        leg=f[v-1:stop-1]
        q=nav['intermediate_target']
        moves=[r['execution'] for r in leg]
        hit=next((z['frame'] for z in moves if q and aligned(z['actual_pose'],q)),None)
        end=moves[-1]['actual_pose']
        check(all(r['prefix_source']==nav['prefix_source'] and r['intermediate_target']==q for r in leg),
              'changed target on carried route')
        item=dict(frame=v,through_entity=stop,decision_intervals=len(leg),status=nav['status'],source=nav['prefix_source'],
                  start_pose=leg[0]['pose'],planned_end=nav['planned_end'],word=nav['word'],ingress=nav['ingress'],
                  planned_xy_m=leg[0]['length_xy_m'],end_pose=end,first_entity_at_target=hit,
                  terminal_state='rejected' if not nav['ok'] else 'reached_intermediate' if hit else 'superseded_before_target',
                  actual_xy_m=sum(e['actual_xy_m'] for e in moves),actual_abs_yaw_rad=sum(abs(e['actual_yaw_rad']) for e in moves),
                  actual_net_yaw_rad=wrap(end[2]-leg[0]['pose'][2]),net_displacement_m=dist(end[:2],leg[0]['pose'][:2]),
                  actual_goal_progress_m=dist(leg[0]['pose'][:2],GOAL[:2])-dist(end[:2],GOAL[:2]),
                  commands=''.join(e['command'] for e in moves),command_counts=dict(Counter(e['command'] for e in moves)),
                  changed_waypoint_decisions=[r['frame'] for r in leg if r['execution']['selected_index'] not in (1,None)],
                  next_decision=stop if stop<=a['n'] else None,
                  next_source=f[stop-1]['prefix_source'] if stop<=a['n'] else None,
                  prior_gates=nav['prior_gates'],scored_gates=nav['scored_gates'],gate_margin=nav['gate_margin'],
                  recorded_proof=nav.get('probe_proof') or nav.get('detour_proof'),
                  recorded_trials=nav['prefix_trials'],why=nav['why'],terminal_reason=nav['terminal_reason'])
        rows.append(item)
    return rows


def finish(a,f):
    v=next(q['frame'] for q in f if not q['ok'])
    rejected=a['permits'][v-1:]
    check(len(rejected)==8 and all(not n['ok'] and n['status']=='no_verified_prefix' and
          not n['word'] and n['path_poses']==0 and n['planned_end'] is None for n in rejected)
          and a['result']['reason']=='eight consecutive rejected decisions'
          and a['result']['first_rejected_ns']==v*TICK and read(a['root']/'first_rejection.json')==rejected[0],
          'termination')
    t=a['entity'][-1]
    end=pose(t)
    check(all(aligned(pose(q),end) for q in a['entity'][v-1:]) and
          all(x['execution']['command']=='S' and x['execution']['selected_index'] is None for x in f[v-1:]),
          'terminal commanded hold')
    totals=[dict(Counter(x[1] for x in n['prefix_trials'])) for n in rejected]
    return dict(first_rejection=v,last_decision=a['n'],rejections=len(rejected),reason=a['result']['reason'],
                status=rejected[0]['status'],trial_counts=totals,unchanged_trials=all(
                n['prefix_trials']==rejected[0]['prefix_trials'] for n in rejected),
                why=[q['why'] for q in rejected],terminal_reason=[q['terminal_reason'] for q in rejected],
                final_goal=GOAL,final_entity=end,remaining_m=dist(end[:2],GOAL[:2]),
                remaining_yaw_rad=abs(wrap(end[2]-GOAL[2])),at_final_goal=False,
                last_readback=dict(frame=a['n']+1,stamp_ns=t['stamp_ns'],entity=end,source_version=t['source_version'],
                nav_ack_ns=t['nav_ack_ns'],points=t['points'],odom_xyyaw=t['odom_xyyaw'],ht=None,navigation_status=None,
                execution_status=None,selected_index=None,stationary=True))


def compare(old,new,fo,fn):
    def fields(a,frames,i):
        f=frames[i-1]; n=a['permits'][i-1]; t=a['entity'][i-1]
        packets=a['pairs']['frames'][str(i*TICK)]
        path=a['msg']['path'][i*TICK]
        return dict(strategy=n['prefix_source'],word=n['word'],ingress=n['ingress'],target=n['intermediate_target'],
                    path_summary=pick(path,('start','start_yaw','end','end_yaw','poses','length_xy_m')),
                    ok=n['ok'],status=n['status'],grid_root=n['grid_root'],motion_into_frame=[t['signed_m'],t['turn_rad']],
                    entity=pose(t),odometry=t['odom_xyyaw'],cloud=t['cloud_sha256'],points=t['points'],
                    ht_cdr=packets['/scout/ht']['sha256'],odom_cdr=packets['/scout/odom']['sha256'],
                    selected_index=f['execution']['selected_index'],selected_symbol=f['execution']['selected_symbol'],
                    command_for_next_frame=pick(f['execution'],('command_signed_m','command_turn_rad')))
    check([q for q in old['cmd'] if not q.startswith(('prefix_profile:=','record:='))]==
          [q for q in new['cmd'] if not q.startswith(('prefix_profile:=','record:='))],'base launch differs')
    changes=sorted(k for k in set(old['src'])|set(new['src']) if old['src'].get(k)!=new['src'].get(k))
    n=min(old['n'],new['n'])
    first={k:None for k in fields(old,fo,1)}
    counts=Counter()
    for i in range(1,n+1):
        a,b=fields(old,fo,i),fields(new,fn,i)
        for k in first:
            if a[k]!=b[k]:
                counts[k]+=1
                if first[k] is None:first[k]=i
    check(first['strategy']==first['word']==first['target']==first['path_summary']==721 and
          first['selected_symbol']==first['command_for_next_frame']==725 and
          first['entity']==first['motion_into_frame']==first['ht_cdr']==first['odom_cdr']==first['cloud']==726,
          'unexpected comparison point')
    return dict(paired_decisions=n,paired_entity_frames=min(len(old['entity']),len(new['entity'])),
                first_difference_v=first,changed_counts={k:counts[k] for k in first},
                changed_source_manifest_keys=changes,command_profile=['probe','sensor'],
                first_choice={tag:fields(a,f,721) for tag,a,f in [('probe',old,fo),('sensor',new,fn)]},
                first_control_difference={tag:fields(a,f,725) for tag,a,f in [('probe',old,fo),('sensor',new,fn)]},
                first_physical_difference={tag:fields(a,f,726) for tag,a,f in [('probe',old,fo),('sensor',new,fn)]},
                scope='按仿真帧对齐。命令按授权帧统计，实体变化在下一帧。两组源文件清单有差异，不能将差异唯一归因于某一处代码。')


def observations(old,new,events):
    """Read 65 original HT messages. Report a null score for every invalid reader."""
    n719,n721=new['permits'][718],new['permits'][720]
    first=n719['probe_proof']; probe=n721['probe_proof']
    check(first['missing_reader']==[32,365,6] and probe['missing_reader']==[31,360,6] and
          probe['predicted_first_unknown']==[[45,418]] and
          first['version']==719 and probe['version']==721 and n721['prefix_source']=='sensor_probe',
          'selected probes')
    check(probe['return_word']==n721['word'][len(n721['ingress']):][::-1].translate(str.maketrans('FR+-','RF-+'))
          and aligned(probe['return_pose'],n721['measured_pose']) and
          probe['measured_approach_margin']>0 and probe['measured_return_margin']>0 and
          probe['axis_xy']==[n721['planned_end'][0],n721['planned_end'][1]-.1725],
          'published return proof')
    refs={'old_route_gate':[32,354,6],'direction_reader':first['missing_reader'],
          'sensor_reader':probe['missing_reader'],'predicted_unknown':probe['predicted_first_unknown'][0],
          'last_approved_reader':[31,359,6]}
    tracks={k:[] for k in refs}
    with ZipFile(new['root']/'rejection_cdr.zip') as archive:
        for v in range(719,new['n']+1):
            ts=v*TICK
            h=new['msg']['ht'][ts]
            layers,valid,flags,rec=grid(archive,new['pairs'],h)
            for k,key in refs.items():
                i,j=[120+round(a/.04)-b for a,b in zip(h['center'][:2],key)]
                check(0<=i<241 and 0<=j<241,'reference outside HT')
                scores=[float(layers['s'+str(d)][i,j]) for d in range(8)] if valid[i,j] else None
                check(scores is None or all(0<=s<=1 for s in scores),'invalid eight-channel score')
                tracks[k].append(dict(frame=v,ht_sha256=rec['sha256'],grid_ij=[i,j],
                    flags={name:bool(layers[name][i,j]) for name in flags},s0_s7=scores,
                    score=scores[key[2]] if scores and len(key)==3 else None))
    replay=read(REPLAY)
    check(replay['archive']==old['pairs']['sha256'] and replay['all_receipts_match'] and
          all(first[k]==v for k,v in replay['query'].items()),'old audit binding')
    for z,s in zip(replay['interval'][:3],tracks['old_route_gate'][:3],strict=True):
        v=z['version']
        check(v==s['frame'] and old['pairs']['frames'][str(v*TICK)]['/scout/ht']['sha256']==s['ht_sha256']
              and old['permits'][v-1]['measured_pose']==new['permits'][v-1]['measured_pose']
              and [32,354,6,50] in z['atoms'][6]['readers'] and z['atoms'][6]['cmd']=='R'
              and z['original_forward']['ok']==(s['score']>=.5),'earlier leg threshold')
    fail=replay['interval'][2]['original_forward']
    check(fail['reason']=='latched_low' and fail['key']==[32,354,6,tracks['old_route_gate'][2]['score'],50]
          and fail['index']==6,'previous proposal gate')
    summary={}
    for k,series in tracks.items():
        start=719 if k in ('old_route_gate','direction_reader') else 721
        stop=721 if start==719 else 776
        window=[x for x in series if start<=x['frame']<=stop]
        def first_after(fn):
            return next((x['frame'] for x in window if x['frame']>start and fn(x)),None)
        summary[k]=dict(key=refs[k],xy_m=[q*.04 for q in refs[k][:2]],choice_frame=start,through_entity=stop,
                        at_choice=window[0],at_stop=window[-1],
                        first_after_measured=first_after(lambda x:x['flags']['me']),
                        first_after_fresh=first_after(lambda x:x['flags']['fresh']),
                        first_after_scored=first_after(lambda x:x['s0_s7'] is not None),
                        fresh_frames=[s['frame'] for s in window[1:] if s['flags']['fresh']],
                        scored_frames=sum(x['s0_s7'] is not None for x in window),
                        scored_through_final_ht=sum(x['s0_s7'] is not None for x in series if x['frame']>=start))
    check(summary['predicted_unknown']['first_after_fresh']==724 and
          all(summary[k]['scored_through_final_ht']==0 for k in ('predicted_unknown','sensor_reader','direction_reader'))
          and not any(x['flags']['fresh'] for k in ('sensor_reader','direction_reader') for x in tracks[k]),
          'unexpected evidence at missing readers')
    # Verify the corresponding return in the other trial, including the actual bytes.
    # This is a joint observation on an identical motion prefix, not a sensor-only gain.
    ts=724*TICK
    old_ht=old['msg']['ht'][ts]
    with ZipFile(old['root']/'rejection_cdr.zip') as z:
        layers,valid,flags,record=grid(z,old['pairs'],old_ht)
        i,j=[120+round(a/.04)-b for a,b in zip(old_ht['center'][:2],refs['predicted_unknown'])]
        hit=tracks['predicted_unknown'][724-719]
        check(hit['ht_sha256']==record['sha256'] and hit['grid_ij']==[i,j] and not valid[i,j]
              and hit['flags']=={k:bool(layers[k][i,j]) for k in flags} and hit['flags']['fresh'],
              'shared return in reference trial')
    root=[a*.04 for a in probe['root'][:2]]
    end=[a*.04 for a in probe['end'][:2]]
    plan_progress=dist(root,GOAL[:2])-dist(end,GOAL[:2])
    check(abs(plan_progress-probe['progress_m'])<1e-12 and end==n721['planned_end'][:2]
          and probe['end'][:3]==[31,371,12] and n721['word'].endswith('R')
          and refs['last_approved_reader']==[31,371-12,6] and refs['sensor_reader']==[31,372-12,6],
          'planned progress and adjacent reverse readers')
    by={r['frame']:r for r in events}
    check(by[719]['through_entity']==721 and not by[719]['first_entity_at_target'] and by[719]['actual_xy_m']==0
          and abs(by[719]['actual_abs_yaw_rad']-.24)<1e-10 and by[721]['first_entity_at_target']==776
          and by[721]['through_entity']==776 and abs(by[721]['planned_xy_m']-by[721]['actual_xy_m'])<1e-8,
          'proposal and physical outcome')
    return dict(summary=summary,tracks=tracks,ht_first=719,ht_last=new['n'],
                paired_first_fresh=dict(frame=724,key=refs['predicted_unknown'],ht_sha256=record['sha256'],
                    shared_by_both_runs=True,first_differing_entity=726,
                    scope='两组第 724 帧的完整 HT 字节一致，均观测到该格。没有证据将首次观测归因于新策略。'),
                sensor_progress=dict(discrete_root_xy_m=root,endpoint_xy_m=end,from_grid_root_m=plan_progress,
                    from_measured_pose_m=by[721]['actual_goal_progress_m'],actual_distance_m=by[721]['actual_xy_m'],
                    net_displacement_m=by[721]['net_displacement_m']),
                next_reverse_boundary=dict(arrival_frame=776,current_reader=summary['last_approved_reader']['at_stop'],
                    next_reader=summary['sensor_reader']['at_stop'],
                    scope='在车心格 (31,371) 朝向 −Y，原路径末端的 s6 读点为 (31,359)。若沿同方向再倒行一格，新增读点 (31,360) 无有效评分。这一步未获下发，也不能解释所有候选路线。'),
                direction_withdrawal=dict(original_proposal=719,changed_at=721,reader=[32,354,6],threshold=.5,
                    current_values=[x['score'] for x in tracks['old_route_gate'][:3]],
                    previous_probe_offline_replay=fail,baseline_replay_sha256=digest(REPLAY),
                    scope='两组该段相同。旧方案的第 7 个动作读取该格，721 帧原始分值低于阈值。latched_low 来自旧组离线复核，非新组在线原因字段。'),
                sensor_return=dict(approved_at=721,return_word=probe['return_word'],inverse_ingress=probe['inverse_ingress'],
                    measured_return_margin=probe['measured_return_margin'],executed_return=False),
                scope='预测未知格与欠缺方向读点是不同栅格。fresh 为当帧新观测，me 可来自历史，方向有效需 me、ph、v 且无 ob。未获评分置空。')


def audit():
    base,test=archive(BASE),archive(TEST)
    runs={}
    for a in (base,test):
        paths,wire=wire_data(a)
        f=frames(a,paths)
        runs[a['root'].name]=dict(path=str(a['root']),frames=f,events=event_rows(a,f),finish=finish(a,f),wire=wire,
                archive_sha256=a['meta']['sha256'],source_sha256=digest(a['root']/'sources.json'),
                counts=dict(entity=a['n']+1,decisions=a['n'],paired_ht=a['n'],execution_status_matches=a['n']-1,
                            status=dict(Counter(q['status'] for q in f)),commands=dict(Counter(q['execution']['command'] for q in f))))
    old,new=runs[BASE.name],runs[TEST.name]
    cmp=compare(base,test,old['frames'],new['frames'])
    obs=observations(base,test,new['events'])
    check(all(row=={'hybrid_budget':5,'no_candidate':2} for row in new['finish']['trial_counts'])
          and not any(new['finish']['why']+new['finish']['terminal_reason']),'rejection basis')
    new['observations']=obs
    return dict(complete=True,runs=runs,comparison=cmp,
                scope=['只读两次已封存仿真。每行 frame 为决策，execution.frame 是下一帧实体回读。命令与相邻实体位姿差分分列。',
                       '路径坐标使用 map 系，米、弧度和纳秒。序号 0 是路径起点。动作串是规划，命令按每次 0.1 秒控制步逐条核对。',
                       'sensor 直接解码全部 Path 与导航状态 CDR。probe 仅用已存路径摘要、动作串和执行回执。两组末次静止回读均无独立 execution_status，采用轨迹内的源状态与实体位置。',
                       '第 784 帧仅有新组实体、里程计和点云记录，无 HT 或导航状态。旧组末帧为第 947 帧。两组均未抵达最终目标。',
                       '中间目标、传感器预测和返回验证均按原帧记录。前缀被替换不表示所有未执行动作均不可行。最终八次拒绝不证明物理上无法通行。'])


if __name__=='__main__':
    report=audit()
    OUT.write_text(json.dumps(report,allow_nan=False,ensure_ascii=False,indent=1)+'\n')
    print(OUT,report['comparison']['first_difference_v'])
