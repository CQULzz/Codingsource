"""Indoor sensor01 and recovery01, recorded motion audit only.

Run from scout_ws: OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 -B tools/inspect_scout/recovery_motion.py
No ROS, GPU, simulation or planning. Input archives are opened read-only after both runs close.
"""
from collections import Counter, defaultdict
from hashlib import sha256
import json
from math import atan2, cos, dist, fsum, hypot, pi, remainder, sin, tau
from pathlib import Path
from zipfile import ZipFile

if __package__:
    from . import door_run as door, sensor_run as sensor
    from .real667_run import Reader
else:
    import door_run as door
    import sensor_run as sensor
    from real667_run import Reader

ROOT = Path('/mnt/data/scout_research_20261219/sim77')
OLD = ROOT/'indoor_door_sensor01'
NEW = ROOT/'indoor_door_recovery01'
OUT = Path(__file__).resolve().parents[2]/'evidence/visual/recovery_motion.json'
TICK, GOAL = door.TICK,door.GOAL
check, read, lines = door.require,sensor.read,sensor.lines
FILES = ('released.json','result.json','sweep.json','passage.json','history.json','rejection_cdr.json',
         'wire.json','wire_index.json','wire_review.json','wire.zip','rejection_cdr.zip',
         'cmd.json','sources.json','trajectory.jsonl','audit.jsonl','step_sha.jsonl','receipts.jsonl','launch.log')


def pending(folder):
    return [f for f in FILES if not (folder/f).is_file() or not (folder/f).stat().st_size]


def ready(folder):
    missing = pending(folder)
    check(not missing, f'{folder.name} pending {missing}')
    release, result, sw, passage, hist, pairs, wire, index, review = (read(folder/f) for f in FILES[:9])
    n = result['actual_navigation_reports']
    check(release['owned_simulations_running']==0 and release['GPU_use_released'] and
          n==hist['reports']==hist['receipt_count']==len(index)==review['matched_both']
          and pairs['total_pairs']==hist['paired_frames']==n-(2 if folder==NEW else 0)
          and hist['missing_observation_for_report_ns']==([351*TICK,553*TICK] if folder==NEW else [])
          and sw['poses']==passage['poses']==hist['entities'] and wire['archived_messages']==2*n
          and review['index_sha256']==door.digest(folder/'wire_index.json') and
          review['wire_zip_sha256']==wire['sha256'] and not review['conflicts'], folder.name+' incomplete')
    return n


def pose(t):
    return [t[k] for k in ('x','y','yaw')]


def symbol(d,w):
    return 'F' if d>0 else 'R' if d<0 else '+' if w>0 else '-' if w<0 else 'S'


def pick(row, fields):
    return {k:row.get(k) for k in fields}


def compact(folder):
    """Read decision and entity ledgers first. Full audit verifies each CDR payload separately."""
    n = ready(folder)
    obs = lines(folder/'trajectory.jsonl')
    nav = [r['result'] for r in lines(folder/'receipts.jsonl')]
    index = read(folder/'wire_index.json')
    pair = read(folder/'rejection_cdr.json')['frames']
    check(len(obs)==n+1 and len(nav)==n, 'interval alignment')
    frames = []
    for i,e in enumerate(obs):
        v,ns=i+1,(i+1)*TICK
        check(e['stamp_ns']==ns and door.aligned(e['odom_xyyaw'],pose(e)), 'entity timeline')
        f = dict(v=v,t_s=i/10,stamp_ns=ns,pose=pose(e),z=e['z'],odom=e['odom_xyyaw'],
                 cloud_sha256=e['cloud_sha256'],points=e['points'],readback_state=e['state'],
                 readback_reason=e['reason'],source_version=e['source_version'],
                 source_command=[e['signed_m'],e['turn_rad']],remaining_m=dist(pose(e)[:2],GOAL[:2]),
                 remaining_yaw_rad=abs(remainder(e['yaw']-GOAL[2],tau)),has_nav=i<n,
                 has_pair=str(ns) in pair,ht_sha256=None,odom_sha256=None,path_sha256=None,nav_sha256=None,
                 command=None,action=None,selected_index=None,selected_xyyaw=None)
        if f['has_pair']:
            p=pair[str(ns)]
            f.update(ht_sha256=p['/scout/ht']['sha256'],odom_sha256=p['/scout/odom']['sha256'])
        if i<n:
            q,after=nav[i],obs[i+1]
            m=index[str(ns)]
            d,w=after['signed_m'],after['turn_rad']
            check(q['version']==after['source_version']==v and q['stamp_ns']==q['map_ns']==q['plan_ns']
                  ==after['source_plan_ns']==after['nav_ack_ns']==ns and after['source_status']==q and
                  q['requested_goal']==q['final_goal']==q['target']==GOAL and
                  door.aligned(q['measured_pose'],pose(e)) and door.aligned(
                  [e['x']+d*cos(e['yaw']),e['y']+d*sin(e['yaw']),e['yaw']+w],pose(after)) and
                  abs(d)<=.060000001 and abs(w)<=.120000001 and not(d and w) and (q['ok'] or not(d or w)),
                  f'approval v{v}')
            f.update(pick(q, ('ok','status','word','ingress','terminal_word','path_poses','path_m','planned_end',
                               'prefix_source','revalidated','intermediate_target','intermediate','at_final_goal',
                               'measured_cells','measured_m2','executed_measured_cells','executed_prior_cells',
                               'executed_unsupported_cells','executed_hard_cells','gate_margin','prior_gates')))
            f.update(path_sha256=m['path']['sha256'],nav_sha256=m['navigation_status']['sha256'],
                     action=symbol(d,w),command=[d,w])
        frames.append(f)
    return dict(name=folder.name,root=str(folder),frames=frames,nav=nav)


def wire(folder, run):
    """Compare archived status with the signed permit and recompute the next step on every Path."""
    check(door.digest(folder/'wire.zip')==read(folder/'wire.json')['sha256'], 'wire hash')
    index = read(folder/'wire_index.json')
    manifest = read(folder/'wire.json')
    execution=defaultdict(list)
    for raw in lines(folder/'audit.jsonl'):
        if raw['topic']=='execution_status':
            q=raw['result']
            check(q['scene']=='indoor' and q['sync_nav'], 'foreign execution')
            execution[q['stamp_ns']].append(q)
    names=set()
    active,wp=[],0
    total=size=0
    worst=[0.,0.]
    unmatched=[]
    rows=run['frames']
    with ZipFile(folder/'wire.zip') as z:
        for row,after,nav in zip(rows[:-1],rows[1:],run['nav'],strict=True):
            key,ns=row['v'],row['stamp_ns']
            entry=index[str(ns)]
            check(set(entry)=={'navigation_status','path'}, 'wire topics')
            for kind in ('navigation_status','path'):
                ref=entry[kind]
                name=ref['name']
                blob=z.read(name)
                check(name not in names and name.endswith('/'+kind+'.cdr') and
                      sha256(blob).hexdigest()==ref['sha256'], 'wire message '+name)
                names.add(name)
                size+=len(blob)
                c=Reader(blob)
                if kind=='navigation_status':
                    s=c.string()
                    check(json.loads(s)==nav and sha256(s.encode()).hexdigest()==ref['utf8_sha256']
                          and ref['matches_executor'] and len(c.b)-c.i<=3, 'status vs receipt')
                    continue
                check(c.header()==(ns,'map') and ref['map_frame'], 'Path header')
                path=[]
                for _ in range(c.u32()):
                    check(c.header()==(ns,'map'), 'waypoint header')
                    (x,y,_z),(a,b,h,k)=c.pose()
                    check(abs(a)+abs(b)+abs(hypot(h,k)-1)<1e-9, 'waypoint quaternion')
                    path.append([x,y,remainder(2*atan2(h,k),tau)])
                check(c.i==len(c.b) and len(path)==ref['poses']==nav['path_poses']
                      and len(path)==(len(nav['word'])+1 if nav['ok'] else 0), 'Path size')
                if path:
                    check(door.aligned(path[0],row['pose']) and door.aligned(path[-1],row['planned_end'])
                          and abs(fsum(dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))-nav['path_m'])<5.1e-6,
                          'Path geometry')
                total+=len(path)
                if path!=active:
                    wp=int(len(path)>1 and door.aligned(path[0],row['odom']))
                active=path
                wp,d,w=sensor.command(row['odom'],path,wp)
                error=[abs(a-b) for a,b in zip((d,w),row['command'])]
                check(max(error)<1e-9, f'Path action v{key}')
                worst=list(map(max,worst,error))
                chosen=wp<len(path)
                if d or w:
                    check(chosen and wp>0 and nav['word'][wp-1]==row['action'], f'word mismatch v{key}')
                status=[x for x in execution[ns+TICK] if x.get('source_version')==key and
                        x['path_stamp_ns']==x['nav_ack_ns']==ns]
                check(len(status)<=1, 'duplicate feedback')
                if status:
                    q=status[0]
                    check(door.aligned(q['entity_xyyaw'],after['pose']) and q['state']==after['readback_state']
                          and q['reason']==after['readback_reason'] and (not chosen or q['waypoint']==wp),
                          f'feedback v{key}')
                else:
                    unmatched.append(key+1)
                row.update(selected_index=wp if chosen else None,selected_xyyaw=path[wp] if chosen else None,
                           feedback_recorded=bool(status))
                if not row['revalidated'] and path:
                    row['path_xyyaw']=path
        last=manifest['last_pair_ns']
        for topic in ('odom','ht'):
            name=f'last/{last}/{topic}.cdr'
            check(sha256(z.read(name)).hexdigest()==rows[last//TICK-1][topic+'_sha256'], 'last sensor pair')
            names.add(name)
        check(len(names)==len(z.namelist()) and names==set(z.namelist()) and
              size==manifest['bytes_uncompressed_commands'] and not manifest['dropped'] and
              not manifest['pair_errors'], 'wire archive extent')
    return dict(verified_paths=len(index),verified_statuses=len(index),path_poses=total,
                max_step_error_m=worst[0],max_turn_error_rad=worst[1],
                missing_execution_feedback_entity_v=unmatched,unpaired_ns=manifest['incomplete'])


def segments(run):
    rows=run['frames']
    starts=[r['v'] for r in rows[:-1] if not r['revalidated']]
    check(starts and starts[0]==1, 'first decision')
    out=[]
    for v,end in zip(starts,starts[1:]+[len(rows)]):
        q=run['nav'][v-1]
        leg=rows[v-1:end-1]
        before,after=rows[v-1],rows[end-1]
        target=q['planned_end']
        hit=next((e['v'] for e in rows[v:end] if target and door.aligned(e['pose'],target)),None)
        check(all(r['planned_end']==target and r['prefix_source']==q['prefix_source'] for r in leg),
              'changed prefix during reuse')
        cmds=[r['command'] for r in leg]
        proof={k:x for k,x in q.items() if ('proof' in k or 'recover' in k) and x is not None}
        out.append(dict(v=v,through_entity_v=end,n_steps=end-v,status=q['status'],source=q['prefix_source'],
                        ok=q['ok'],word=q['word'],ingress=q['ingress'],planned_m=q['path_m'],planned_end=target,
                        start_pose=before['pose'],actual_end=after['pose'],first_entity_at_target=hit,
                        forward_m=fsum(max(d,0) for d,w in cmds),reverse_m=fsum(max(-d,0) for d,w in cmds),
                        distance_m=fsum(abs(d) for d,w in cmds),abs_turn_rad=fsum(abs(w) for d,w in cmds),
                        net_xy_m=dist(before['pose'][:2],after['pose'][:2]),
                        goal_progress_m=before['remaining_m']-after['remaining_m'],
                        actions=''.join(r['action'] for r in leg),proof=proof,terminal_reason=q.get('terminal_reason'),
                        trials=q.get('prefix_trials'),why=q.get('why'),next_source=after.get('prefix_source'),
                        next_status=after.get('status')))
    return out


def differences(a,b):
    k=min(len(a['frames']),len(b['frames']))
    m=min(len(a['nav']),len(b['nav']))
    entity_fields=('pose','odom','cloud_sha256','points','source_command','z','readback_state')
    command_fields=('ok','status','prefix_source','word','planned_end','ingress','path_sha256','nav_sha256',
                    'command','action','selected_index','selected_xyyaw','measured_cells','ht_sha256','odom_sha256')
    result={}
    for key in entity_fields+command_fields:
        count=k if key in entity_fields else m
        valid=[i for i in range(count) if key not in ('ht_sha256','odom_sha256') or (a['frames'][i]['has_pair'] and b['frames'][i]['has_pair'])]
        diff=[i+1 for i in valid if a['frames'][i][key]!=b['frames'][i][key]]
        result[key]=dict(comparable=len(valid),first_v=diff[0] if diff else None,differences=len(diff))
    return dict(common_entities=k,common_decisions=m,fields=result)


def inspect(folder):
    run=compact(folder)
    raw=door.load(str(folder))
    check(raw['finished'] and raw['checks']['fully_matched_motion'], 'unmatched movement')
    scan=sensor.process(folder,raw)
    n=len(run['nav'])
    check(len(scan)==n and all(s['frame']==r['v'] and s['ns']==r['stamp_ns'] and s['points']==r['points']
                               for r,s in zip(run['frames'][:-1],scan,strict=True)), 'perception timeline')
    run.update(checks=raw['checks'],result=raw['result'],sweep=raw['sweep'],passage=raw['passage'],
               launch=raw['command'],sha256=raw['input_sha256']|{k:door.digest(folder/k) for k in FILES
                                                               if k not in raw['input_sha256']},
               perception=raw['perception'],wire=wire(folder,run),segments=segments(run))
    return run


def line_distance(p,a,b):
    u,v=b[0]-a[0],b[1]-a[1]
    k=u*u+v*v
    f=max(0,min(1,((p[0]-a[0])*u+(p[1]-a[1])*v)/k)) if k else 0
    return hypot(p[0]-a[0]-u*f,p[1]-a[1]-v*f)


def check_retreat(run,v0,v1,anchor,first_new,preview_edges,preview_readback):
    rows=run['frames']
    seen=lambda v: rows[v-1]['pose']
    n=run['nav'][v0-1]
    end=run['nav'][v1-1]
    p=n['recovery_proof']
    b=p['branch']
    delta=v1-v0
    check(p['anchor_version']==anchor==v0-delta and door.aligned(p['anchor'],seen(anchor))
          and end['recovery_proof']['arrival']==v1 and n['prefix_source']=='measured_retreat'
          and all(door.aligned(seen(v0+k),seen(v0-k)) for k in range(delta+1))
          and all(r['prefix_source']=='measured_retreat' and r['executed_prior_cells']==0 and
                  r['executed_measured_cells']>0 and not r['executed_unsupported_cells']
                  and not r['executed_hard_cells'] and r['has_pair'] for r in rows[v0-1:v1-1]),
          'actual reverse traversal')
    check(all(r['action']==('F' if v0==776 else 'R') and abs(abs(r['command'][0])-.04)<1e-8
              for r in rows[v0-1:v1-1]), 'recovery signed command')
    old=[seen(v) for v in range(1,v0+1)]
    d=lambda v:min(line_distance(seen(v),a,z) for a,z in zip(old,old[1:]))
    first=next(v for v in range(v1+1,len(rows)+1) if d(v)>1e-7)
    check(first==first_new, f'unseen trajectory starts at {first}')
    common=0
    for a,z in zip(b['word'],end['word']):
        if a!=z:break
        common+=1
    check(common==preview_edges and all(r['has_pair'] for r in rows[v0-1:v1+15]),'preview')
    point=[.04*x for x in b['end'][:2]]
    hits=[r['v'] for r in rows[v1:] if dist(r['pose'][:2],point)<1e-7]
    check((hits[0] if hits else None)==preview_readback,'preview endpoint')
    return dict(begin=v0,anchor_source=anchor,arrival=v1,anchor_pose=seen(v1),exact_reverse_steps=delta,
                action=rows[v0-1]['action'],distance_m=delta*.04,
                preview=b['word'],preview_end_xy=point,first_permit=end['word'],
                preview_permit_common_edges=common,preview_endpoint_readback=preview_readback,
                first_xy_off_prior_polyline=first_new,distance_off_prior_polyline_m=d(first_new),
                reader=p['reader'],next_kind=end['prefix_source'],next_target=end['planned_end'])


def finish(a,b):
    comp=differences(a,b)
    f=comp['fields']
    c=b['checks']
    check(f['ht_sha256']['comparable']==f['odom_sha256']['comparable']==781 and
          all(f[k]['first_v']==777 for k in ('pose','source_command','cloud_sha256','ht_sha256','odom_sha256'))
          and all(f[k]['first_v']==776 for k in ('ok','planned_end','command','word','path_sha256')) and
          c['raw_pairs']==1095 and c['controller_raw_prefix_frames']==350 and
          c['missing_raw_pair_ns']==[351*TICK,553*TICK,1098*TICK] and
          c['missing_ns']['ht']==[349*TICK,1098*TICK] and c['recorded_receipts']==1097,
          'non-contiguous CDR and stable command alignment')
    q=read(NEW/'paired.json')
    check(q['first_plan_version']==q['first_control_source_version']==776 and
          q['first_control_result_entity']==777 and q['common_complete_raw_control_prefix']==350 and
          q['same_scene_mesh'] and q['expected_source_delta'],'pair report')
    comp.update(raw_equal_versions_before_divergence=774,raw_missing_v=[351,553],
                main_ht_summary_missing_v=[349],common_continuous_raw_prefix=350,
                raw_complete_across_v776_to_v1097=all(r['has_pair'] for r in b['frames'][775:1097]),
                paired_sha256=door.digest(NEW/'paired.json'))
    retreats=[check_retreat(b,776,798,754,805,4,808),check_retreat(b,1027,1055,999,1060,2,None)]
    check(all(not q['ok'] and q['status']=='no_verified_prefix' and
              Counter(t[1] for t in q['prefix_trials'])=={'hybrid_budget':6 if q['version']<1094 else 7} for q in b['nav'][-8:])
          and all(not any(r['source_command']) and r['readback_state']=='stopped' for r in b['frames'][-8:])
          and door.aligned(b['frames'][-1]['pose'],b['frames'][967]['pose'])
          and not c['arrived'] and not c['body_passed'],'terminal rejection and repeated hub')
    for r in (a,b):
        del r['nav']
        r['frames']=[{k:q[k] for k in ('v','pose','source_command','readback_state','has_pair',
            'has_nav','action','command','selected_index','selected_xyyaw','remaining_m','measured_cells',
            'executed_measured_cells','executed_prior_cells','prefix_source','status','ok') if k in q}
                     for q in r['frames']]
    return dict(scope='Entity readbacks, signed control, archived Path and status. No missing HT reconstructed. '
                'Preview branches are never assumed to execute. First new XY tests distance to all prior recorded segments.',
                reference=a,candidate=b,comparison=comp,retreats=retreats)


if __name__=='__main__':
    report=finish(inspect(OLD),inspect(NEW))
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')
    print(OUT,door.digest(OUT),report['retreats'])
