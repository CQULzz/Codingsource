#!/usr/bin/env python3
"""Offline paired analysis. Reads only the frozen archive and two completed run folders."""
from collections import Counter, defaultdict
from pathlib import Path
from hashlib import sha256
from statistics import median
import json
import math
import re
import tarfile

HERE = Path(__file__).resolve().parent
TICK = 100_000_000
BUDGET = 390
POLICIES = ('rate', 'pair')
FILES = ('cmd.json', 'build.json', 'result.json', 'trajectory.jsonl', 'audit.jsonl', 'launch.log', 'sweep.json')
CHECKPOINTS = (1,22,42,62,87,176,281)
EPS = 1.e-6
DEFAULTS = dict(domain_id='77',rviz='true',use_sim_time='true',policy='pair',goal='',
                scene='indoor',variance_profile='cmu',sim_step_period='0.1',sim_nav_timeout='120.0')
HEADER = ['ros2','launch','scout_bringup','exploration.launch.py']


def sha(p):
    return sha256(p.read_bytes()).hexdigest()


def frozen():
    expected = {}
    for row in (HERE/'sources.sha256').read_text().splitlines():
        digest, file = row.split(None, 1)
        assert file not in expected
        expected[file] = digest
    with tarfile.open(HERE/'src.tar.gz') as archive:
        actual = {}
        for item in archive:
            if item.isdir():
                continue
            if not item.isfile() or item.name in actual:
                raise ValueError('Unexpected archive entry: '+item.name)
            actual[item.name] = sha256(archive.extractfile(item).read()).hexdigest()
        module = archive.extractfile('src/scout_perception/scout_perception/upstream.py').read().decode()
        text = archive.extractfile('src/scout_bringup/scout_bringup/launch_system.py').read().decode()
        args = dict(re.findall(r'DeclareLaunchArgument\("([^"]+)", default_value="([^"]*)"',text))
        # simulation is the later declaration for shared parameter names.
        assert all(args.get(k)==v for k,v in DEFAULTS.items() if k not in ('domain_id','goal'))
        assert '*common(mode, True, "", "77")' in text
    pins = {label:re.search("^"+var+"='([0-9a-f]{64})'",module,re.M)[1] for label,var in (
            ('weight_sha256','WEIGHT'),('mapper_profile','PROFILE'),('model_sha256','MODEL'))}
    return dict(files=len(expected),archive_matches_manifest=actual==expected,
                manifest_sha256=sha(HERE/'sources.sha256'),archive_sha256=sha(HERE/'src.tar.gz'),
                base_head=(HERE/'base_head.txt').read_text().strip(),pins=pins,
                defaults=DEFAULTS,runner_sha256={x:sha(HERE/x) for x in ('run.py','run.bash')})


def pose(r):
    return [r['x'],r['y'],r['yaw']]


def error(a,b):
    return dict(xy_m=math.dist(a[:2],b[:2]),yaw_rad=math.remainder(a[2]-b[2], math.tau))


def near(a,b):
    e = error(a,b)
    return e['xy_m'] < EPS and abs(e['yaw_rad']) < EPS


def outside_body(p,half_length=.465,half_width=.35):
    x,y,a = p
    u,v = math.cos(a),math.sin(a)
    return math.hypot(max(abs(x*u+y*v)-half_length,0),max(abs(-x*v+y*u)-half_width,0)) > 3.+1e-9


def outside_length(a,b):
    """Exact length outside the start-centred 3 m disk on a straight entity step."""
    x,y = a[:2]
    dx,dy = b[0]-x,b[1]-y
    d = math.hypot(dx,dy)
    if d == 0:
        return 0.
    c = -(x*dx+y*dy)/d
    r2 = 9.-((x*dy-y*dx)/d)**2
    if r2 <= 0:
        return d
    r = math.sqrt(r2)
    return d-max(0.,min(d,c+r)-max(0.,c-r))


def parse_launch(path):
    head,metrics,duplicate = [],{},[]
    text = path.read_text(errors='replace')
    for line in text.splitlines():
        if '[scout_perception]:' not in line or '{' not in line:
            continue
        try:
            row = json.loads(line[line.index('{'):])
        except ValueError:
            continue
        if 'weight_sha256' in row:
            head.append(row)
        elif 'ht_ms' in row:
            if row['ns'] in metrics:
                duplicate.append(row['ns'])
            metrics[row['ns']] = row
    return dict(startup=head,ready=re.findall(r'SCOUT_READY (\w+ \d+ \d+)',text),
                mesh=re.findall(r'SCOUT_MESH ([^\r\n]+)',text),
                duplicate_metric_stamps=duplicate,frame_metrics=len(metrics),
                errors=[s for s in ('SCOUT_FAULT','SCOUT_SETUP_ERROR','Traceback (most recent call last)') if s in text]), metrics


def load(d, policy, snapshot):
    src = {k:sha(d/k) for k in FILES}
    def obj(name):
        return json.loads((d/name).read_text())
    def rows(name):
        return [json.loads(s) for s in (d/name).read_text().splitlines() if s.strip()]
    cmd,build,result,sweep = map(obj,('cmd.json','build.json','result.json','sweep.json'))
    args = dict(DEFAULTS)
    raw = {}
    for item in cmd[4:]:
        k, sep, v = item.partition(':=')
        if not sep or k in raw:
            raise ValueError('bad or repeated launch argument '+item)
        raw[k] = v
        if k!='record':
            args[k] = v
    gpu,metrics = parse_launch(d/'launch.log')
    stream = defaultdict(dict)
    states = defaultdict(list)
    counts = Counter()
    duplicates,errors = [],[]
    for a in rows('audit.jsonl'):
        k = a['topic']
        counts[k] += 1
        r = a.get('result',a)
        if 'error' in a:
            errors.append(a)
        if 'stamp_ns' not in r:
            continue
        t = r['stamp_ns']
        if k=='execution_status':
            states[t].append(r)
        else:
            if t in stream[k]:
                duplicates.append([k,t])
            stream[k][t] = r
    track = rows('trajectory.jsonl')
    tr = {q['stamp_ns']:q for q in track}
    nav = stream['navigation_status']
    if not nav or not track:
        raise ValueError('empty trajectory or navigation log: '+policy)
    expected = [i*TICK for i in range(1,BUDGET+1)]
    stamps = [q['stamp_ns'] for q in track]
    issues = defaultdict(list)
    warnings = defaultdict(list)
    for t,q in tr.items():
        for k in ('points','odom'):
            if t not in stream[k]:
                issues['missing_'+k].append(t)
        if (t in stream['points'] and q['points']!=stream['points'][t]['points']) or q['points']<=0:
            issues['cloud_count'].append(t)
        if not re.fullmatch('[a-f0-9]{64}',q.get('cloud_sha256','')):
            issues['cloud_hash'].append(t)
        o = stream['odom'].get(t)
        if not near(pose(q),q['odom_xyyaw']) or (o and not near(pose(q),[*o['xyz'][:2],o.get('yaw',q['yaw'])])):
            issues['odom_entity'].append(t)
        if any(not near(pose(q),e['entity_xyyaw']) for e in states[t]):
            issues['execution_pose'].append(t)
        if not any(e['state']==q['state'] for e in states[t]):
            warnings['missing_duplicate_execution_event'].append(t)
        if t==TICK:
            if not near(pose(q),[0,0,0]) or q['state']!='idle':
                issues['start'].append(t)
            continue
        prev = nav.get(t-TICK)
        if (not prev or q['nav_ack_ns']!=t-TICK or q['source_plan_ns']!=t-TICK
                or q['source_version']!=prev['version']):
            issues['ack_source'].append(t)
        if (q['signed_m'] or q['turn_rad']) and (not prev or not prev['ok']):
            issues['unapproved_motion'].append(t)
    complete = set()
    for t,n in nav.items():
        missing = [k for k in ('ht','elevation','global_path','path','points','odom') if t not in stream[k]]
        if missing or t not in tr or t not in metrics:
            issues['incomplete_nav'].append([t,missing])
            continue
        q,h,g,p = tr[t],stream['ht'][t],metrics[t],stream['path'][t]
        if not (n['version']*TICK==n.get('map_ns',t)==n['stamp_ns']==n['plan_ns']==t and
                near(n['measured_pose'],pose(q)) and n['path_poses']==p['poses']):
            issues['nav_pose_plan'].append(t)
            continue
        if not (g['points']==q['points'] and g['source']=='sim' and g['frame']*TICK==t
                and g['map_ms']>0 and g['ht_ms']>0 and g['torch_peak_bytes']>0 and g['cupy_pool_bytes']>0
                and g['scored']==h['all_eight_valid'] and g['measured']==h['me']
                and all('s'+str(i) in h['layers'] for i in range(8))):
            issues['gpu_ht'].append(t)
            continue
        u = stream['untraversed'].get(t)
        if not u or u['marked_cells']!=n.get('untraversed_cells'):
            issues['untraversed_grid'].append(t)
        if (p['poses'] and (not near([*p['start'][:2],p['start_yaw']],pose(q))
                or not near([*p['end'][:2],p['end_yaw']],n['target'])
                or abs(p['length_xy_m']-n['path_m'])>1.e-5)):
            issues['path_geometry'].append(t)
        if not all(abs(n[k+'_cells']*.0016-n[k+'_m2']) < 1e-5 for k in ('measured','observed','untraversed')):
            issues['area'].append(t)
            continue
        if t-TICK in nav and any(n[k]<nav[t-TICK][k] for k in ('observed_cells','measured_cells')):
            issues['coverage_not_monotonic'].append(t)
        if not any(e['path_stamp_ns']==t for e in states[t]) and n['ok']:
            warnings['missing_same_stamp_path_event'].append(t)
        if (t+TICK in tr and tr[t+TICK]['nav_ack_ns']==tr[t+TICK]['source_plan_ns']==t
                and tr[t+TICK]['source_version']==n['version']):
            complete.add(t)
    chosen = {t:n for t,n in nav.items() if n.get('ok') and n.get('exploration_choice')
              and n.get('decision_status')=='selected' and n.get('decision_version')==n['version']}
    choice_errors = []
    for t,n in chosen.items():
        c = n['exploration_choice']
        menu = c.get('same_menu',{})
        if (c.get('policy')!=policy or not menu or any(
               menu.get('first_diff_'+k)!=(menu.get(k+'_end')!=c['end']) for k in ('rate','approx'))
                or (policy=='rate' and menu.get('first_diff_rate'))):
            choice_errors.append(t)
    runtime = gpu['startup'][0] if len(gpu['startup'])==1 else {}
    checks = dict(exact_launch=cmd[:4]==HEADER and args==dict(DEFAULTS,policy=policy)
                  and Path(raw.get('record','')).parts[-2:]==(d.name,'audit.jsonl'),
                  build=build.get('sources_manifest_sha256')==snapshot['manifest_sha256']
                  and build.get('domain')==77 and build.get('policy')==policy and build.get('frame_budget')==BUDGET
                  and build.get('sim_tick_ns')==TICK and bool(re.fullmatch('[a-f0-9]{64}',build.get('install_sha256',''))),
                  gpu=all(runtime.get(k)==v for k,v in snapshot['pins'].items())
                  and runtime.get('variance_profile')=='cmu' and runtime.get('variance_tick_ns')==200000000
                  and runtime.get('variance_per_tick')==.0001 and bool(runtime.get('torch_cuda'))
                  and bool(runtime.get('device')) and not gpu['duplicate_metric_stamps'],
                  world=gpu['ready']==['indoor 48845 5'] and len(gpu['mesh'])==1,
                  no_runtime_fault=not gpu['errors'] and not errors,
                  entity_budget=stamps==expected and result['reason']=='39 s entity budget reached',
                  clean_exit=result['rc']==0,geometry=sweep.get('ok') and sweep.get('trajectory_sha256')==src['trajectory.jsonl'],
                  unique_topic_stamps=not duplicates, alignment=not issues,
                  choice_fields=bool(chosen) and not choice_errors,
                  full_ack_prefix=complete.issuperset(expected[:-1]))
    info = dict(folder=d.name, input_sha256=src, cmd=cmd, effective_arguments=args, build=build,
                result=result, runtime=gpu, topic_counts=dict(counts), checks=checks,
                diagnostics=dict(alignment=dict(issues),redundant_status_warnings=dict(warnings),choice_errors_ns=choice_errors,duplicates=duplicates,
                                 audit_errors=errors,nav_without_next_confirmed_step_ns=sorted(set(nav)-complete),
                                 entity_without_navigation_ns=sorted(set(tr)-set(nav))),
                mesh_sha256=sweep.get('mesh_sha256'), sweep_ok=sweep.get('ok'),entity_samples=len(tr),
                reached_messages=sum(e['state']=='reached' for events in states.values() for e in events))
    return dict(info=info,tr=tr,nav=nav,chosen=chosen,complete=complete,states=states,stream=stream,metrics=metrics)


def lengths(run):
    total = rev = turn = out = 0.
    first_centre = first_body = first_padded = None
    centre_frames = body_frames = 0
    previous = [0.,0.,0.]
    rows = {}
    for t,q in sorted(run['tr'].items()):
        p = pose(q)
        total += math.dist(previous[:2],p[:2])
        rev += max(0.,-q['signed_m'])
        turn += abs(math.remainder(p[2]-previous[2],math.tau))
        out += outside_length(previous,p)
        previous = p
        if math.hypot(*p[:2])>3.+1e-9:
            centre_frames += 1
            first_centre = first_centre or t
        if outside_body(p):
            body_frames += 1
            first_body = first_body or t
        if first_padded is None and outside_body(p,.485,.370):
            first_padded = t
        rows[t] = dict(path_m=round(total,8),reverse_m=round(rev,8),turn_rad=round(turn,8),
                       outside_centre_path_m=round(out,8),first_centre_outside_ns=first_centre,
                       first_whole_body_outside_ns=first_body,centre_outside_frames=centre_frames,
                       whole_body_outside_frames=body_frames,first_planner_padded_body_outside_ns=first_padded)
    return rows


def decision(run,t):
    n = run['chosen'][t]
    c = n['exploration_choice']
    return dict(version=n['version'],id=n['decision_id'],target=n['target'],goal_type=n['goal_type'],
                policy=c.get('policy'),end=c['end'],candidates=n['exploration_candidates'],
                predicted_gain=c['gain'],predicted_union=c['predicted_union'],score=c['score'],
                same_menu=c.get('same_menu'),successor=n.get('successor'),
                trials=n['continuation_trials'],verified_continuations=n['verified_continuations'],
                word=n['word'],connectors=n['connectors'],stats=n['stats'],planner_ms=n['planner_ms'],
                path={k:v for k,v in run['stream']['path'][t].items() if k!='received_ns'},
                global_path={k:v for k,v in run['stream']['global_path'][t].items() if k!='received_ns'})


def confirmed(run, end_stamp):
    """One reached decision per bound plan, independently matched to the readback."""
    good = {}
    unmatched = []
    for t,q in run['tr'].items():
        if t>end_stamp or q['state']!='reached':
            continue
        s = q['source_plan_ns']
        n = run['nav'].get(s,{})
        if (s not in run['complete'] or n.get('decision_id') is None or not n.get('target')
                or q['nav_ack_ns']!=s or not near(n['target'],pose(q))
                or not any(e['path_stamp_ns']==s and e['state']=='reached' and near(n['target'],e['entity_xyyaw'])
                           for u in (s,t) for e in run['states'][u])):
            unmatched.append(t)
            continue
        good.setdefault(n['decision_id'],dict(decision_id=n['decision_id'],target=n['target'],
                        path_version=n['version'],confirmed_ns=t))
    return list(good.values()),unmatched


def summarize(run,cut):
    tr,nav = run['tr'],run['nav']
    times = list(range(TICK,cut+1,TICK))
    selected = [decision(run,t) for t in times if t in run['chosen']]
    final = BUDGET*TICK
    q = tr.get(final)
    confirmed_all,unmatched = confirmed(run,final)
    arrived = [r for r in confirmed_all if r['confirmed_ns']<=cut]
    valid = [nav[t] for t in times]
    info = run['info']
    info['entity_39s'] = (dict(**run['lengths'][final],pose=pose(q),state=q['state'],
                           points=q['points'],cloud_sha256=q['cloud_sha256'],
                           source_version=q['source_version'],confirmed_arrivals=confirmed_all,
                           unmatched_reached_readback_ns=unmatched,
                           target_error=error(nav[q['source_plan_ns']]['target'],pose(q))
                           if nav.get(q['source_plan_ns'],{}).get('target') else None) if q else None)
    info['selections'] = selected
    info['scan_hash_chain_sha256'] = sha256(''.join(
        f"{t} {run['tr'][t]['cloud_sha256']}\n" for t in sorted(run['tr'])).encode()).hexdigest()
    for i,d in enumerate(selected):
        if not d['successor']:
            continue
        reached = next((v for v in confirmed_all if v['decision_id']==d['id']),None)
        nxt = selected[i+1] if i+1<len(selected) else None
        d['next_choice_after_reach'] = None
        if reached and nxt and reached['confirmed_ns']==nxt['version']*TICK:
            d['next_choice_after_reach'] = dict(version=nxt['version'],actual=nxt['target'],
                matches_prediction=near(nxt['target'],d['successor']['target']),
                actual_minus_prediction=error(nxt['target'],d['successor']['target']))
    missing = [r for r in valid if not r['ok']]
    info['through_common_cutoff'] = dict(
        **sample(run,cut),decisions=len(selected),arrivals=len(arrived),
        confirmed_arrival_ids=[x['decision_id'] for x in arrived],
        no_selected_successor=sum(not d['successor'] for d in selected),
        without_verified_continuation=sum(not d['verified_continuations'] for d in selected),
        chosen_verified_successors=sum(bool((d['successor'] or {}).get('verified')) for d in selected),
        verified_continuations=sum(d['verified_continuations'] for d in selected),
        continuation_trials=sum(d['trials'] for d in selected),
        changed_vs_same_menu={k:sum(d['same_menu']['first_diff_'+k] for d in selected if d['same_menu'])
                              for k in ('rate','approx')},
        navigation_status_counts=dict(Counter(n['status'] for n in valid)),
        not_ok_frames=len(missing),not_ok_status_counts=dict(Counter(n['status'] for n in missing)),
        rejected_decision_causes=dict(Counter(k for n in missing for k in n.get('decision_causes',[]))),
        execution_rejection_stamps_ns=sorted({t for t in times for e in run['states'][t]
                                             if e['state'] in ('rejected','fault','failed')}),
        trajectory_state_counts=dict(Counter(tr[t]['state'] for t in times)),
        initial_measured_m2=valid[0]['measured_m2'],measured_gain_m2=round(valid[-1]['measured_m2']-valid[0]['measured_m2'],6),
        measured_m2_sample_mean=round(sum(n['measured_m2'] for n in valid)/len(valid),6),
        median_new_decision_planner_ms=median(d['planner_ms'] for d in selected) if selected else None,
        median_gpu_ht_ms=median(run['metrics'][t]['ht_ms'] for t in times),
        median_gpu_mapping_ms=median(run['metrics'][t]['map_ms'] for t in times),
        executed_prior_frames=sum(bool(n.get('executed_prior_cells')) for n in valid),
        executed_unsupported_frames=sum(bool(n.get('executed_unsupported_cells')) for n in valid),
        executed_hard_frames=sum(bool(n.get('executed_hard_cells')) for n in valid))
    return info


def sample(run,t):
    n,q = run['nav'][t],run['tr'][t]
    return dict(version=n['version'],stamp_ns=t,entity=pose(q),decision_id=n.get('decision_id'),
                nav_status=n['status'],target=n.get('target'),points=q['points'],cloud_sha256=q['cloud_sha256'],
                measured_m2=n['measured_m2'],observed_m2=n['observed_m2'],untraversed_m2=n.get('untraversed_m2'),
                scored=n.get('scored'),veto=n.get('veto'),**run['lengths'][t])


def compare(rate,pair,snapshot):
    runs = dict(rate=rate,pair=pair)
    for run in runs.values():
        run['lengths'] = lengths(run)
    common = rate['complete'] & pair['complete']
    cut = 0
    while cut+TICK in common and cut+TICK <= BUDGET*TICK:
        cut += TICK
    if not cut:
        raise ValueError('no common confirmed observation prefix')
    a,b = rate['info'],pair['info']
    def no_policy(obj):
        return {k:v for k,v in obj.items() if k!='policy'}
    checks = dict(
        archive_matches_manifest=snapshot['archive_matches_manifest'],
        per_arm_checks=all(all(run['info']['checks'].values()) for run in runs.values()),
        only_policy_and_record_path_change=no_policy(a['effective_arguments'])==no_policy(b['effective_arguments'])
            and a['effective_arguments']['policy']=='rate' and b['effective_arguments']['policy']=='pair',
        install_build_identical=no_policy(a['build'])==no_policy(b['build']),
        gpu_startup_identical=a['runtime']['startup']==b['runtime']['startup'] and len(a['runtime']['startup'])==1,
        scene_mesh_identical=bool(a['mesh_sha256']) and a['mesh_sha256']==b['mesh_sha256'],
        expected_common_confirmed_prefix=cut>=(BUDGET-1)*TICK)
    times = range(TICK,cut+1,TICK)
    def first(predicate, stamps=times):
        return next((t for t in stamps if predicate(t)),None)
    raw_common = sorted(set(rate['tr']) & set(pair['tr']))
    first_scan = first(lambda t:rate['tr'][t]['cloud_sha256']!=pair['tr'][t]['cloud_sha256'], raw_common)
    first_pose = first(lambda t:not near(pose(rate['tr'][t]),pose(pair['tr'][t])),raw_common)
    first_choice = first(lambda t:(rate['chosen'].get(t,{}).get('exploration_choice') or {}).get('end') !=
                                  (pair['chosen'].get(t,{}).get('exploration_choice') or {}).get('end'))
    first_path = first(lambda t:(rate['nav'][t].get('word'),rate['nav'][t].get('target')) !=
                                (pair['nav'][t].get('word'),pair['nav'][t].get('target')))
    def ht_summary(run,t):
        return {k:v for k,v in run['stream']['ht'][t].items() if k!='received_ns'}
    first_ht = first(lambda t:ht_summary(rate,t)!=ht_summary(pair,t))
    through = first_choice or cut
    checks['scans_equal_through_first_choice_difference'] = first_scan is None or first_scan>through
    checks['poses_equal_through_first_choice_difference'] = first_pose is None or first_pose>through
    checks['ht_summaries_equal_through_first_choice_difference'] = first_ht is None or first_ht>through
    branch = {}
    if first_choice:
        for k,r in runs.items():
            branch[k] = dict(observation=sample(r,first_choice),
                             selection=decision(r,first_choice) if first_choice in r['chosen'] else None)
        left,right = (branch[k]['selection'] for k in POLICIES)
        if left and right and left['same_menu'] and right['same_menu']:
            checks['same_counterfactual_rankings_at_divergence'] = all(
                left['same_menu'][k]==right['same_menu'][k]
                for k in ('rate_end','rate_score','approx_end','approx_next','approx_score'))
            checks['both_match_same_menu_rate_result'] = (
                left['end']==left['same_menu']['rate_end']==right['same_menu']['rate_end'])
    checkpoints = sorted({i*TICK for i in CHECKPOINTS if i*TICK<=cut}|{cut})
    common_summary = {k:summarize(r,cut) for k,r in runs.items()}
    keys = ['measured_m2','observed_m2','untraversed_m2','path_m','reverse_m','turn_rad','outside_centre_path_m']
    def difference(t):
        x,y = sample(rate,t),sample(pair,t)
        return {k:round(y[k]-x[k],8) if x[k] is not None and y[k] is not None else None for k in keys}
    curve = []
    for t in times:
        x,y = sample(rate,t),sample(pair,t)
        curve.append([t//TICK,*[r[k] for r in (x,y) for k in keys]])
    return dict(status='complete' if all(checks.values()) else 'review_required',
                checks=checks,common_confirmed_cutoff_ns=cut,common_confirmed_samples=cut//TICK,
                first_difference_ns=dict(selected_endpoint=first_choice,issued_word_or_target=first_path,
                    entity_pose=first_pose,cloud_payload_sha256=first_scan,ht_summary=first_ht),
                identical_scan_hash_prefix_frames=sum(t<(first_scan or math.inf) for t in raw_common),
                identical_scan_hashes_total=sum(rate['tr'][t]['cloud_sha256']==pair['tr'][t]['cloud_sha256'] for t in raw_common),
                first_different_choice=branch,arms=common_summary,
                checkpoints=[dict(version=t//TICK,rate=sample(rate,t),pair=sample(pair,t),pair_minus_rate=difference(t))
                             for t in checkpoints],
                common_end_pair_minus_rate=difference(cut),
                curve_columns=['version']+[arm+'_'+k for arm in POLICIES for k in keys],curve=curve)


def main():
    snapshot = frozen()
    folders = {k:HERE.parent/('indoor_explorelongrviz'+k+'39') for k in POLICIES}
    missing = {k:[f for f in FILES if not (d/f).is_file() or not (d/f).stat().st_size] for k,d in folders.items()}
    doc = dict(frozen=snapshot,method=[
        'Both entity runs use 390 ticks of 100 ms. The primary comparison takes the longest contiguous common prefix with same-stamp sensor, GPU, HT, navigation and path evidence plus a next-step trajectory acknowledgement. The entity at 39.0 s is reported separately. Missing final coverage is not imputed.',
        'A selection is counted only at its own decision_version. A reached decision requires a matching execution event and a next-frame reached Gazebo readback agreeing within 1e-6 m/rad with the source plan target. Duplicate reached messages do not count twice.',
        'The same_menu rate and approx choices are logged counterfactual rankings of the same certified first-leg candidates. approx uses an optimistic second-leg time bound. Compare full x,y,heading,gear endpoint keys. Counterfactuals are not independent closed-loop trials.',
        'Measured means cumulative directly measured grid area. Observed additionally includes hard cells. The fixed 3 m prior is never added. Untraversed is the logged measured undriven area, not monotonically cumulative. No map-area denominator is assumed.',
        'Path length sums Gazebo centre XY differences. Outside path clips each straight centre segment to the exterior of the 3 m disk. Whole-body outside uses the physical 0.930 x 0.700 m rectangle at sampled poses. The 0.970 x 0.740 m planner envelope is labelled separately. The fixed origin is checked on both runs.',
        'The canonical receipt is the matching source_plan_ns, nav_ack_ns and source_version in the next entity readback. Missing duplicate execution-status events are listed separately and never replace a missing acknowledgement.',
        'Time values use simulation stamps. Source, launch, build, GPU and geometry fingerprints constrain logged inputs. Original scan hashes are those recorded over PointCloud2.data by the executor, not a new hash of raw bag messages.'
    ],limitations=[
        'One run per policy on one scene and a short common horizon do not establish statistical significance, task completion, or general superiority. A later scan divergence is an expected effect of different commands.',
        'No raw bag is available here. Matching scan hashes and HT counts do not prove bitwise equality of all GPU tensors or of the complete candidate menus. same_menu exposes the two winners, not every losing candidate or its path.',
        'No selected successor is distinct from a failed navigation decision. An unverified or absent candidate is not evidence of physical impossibility. A predicted successor alone does not prove that the second leg ran.',
        'The launch command and runtime fingerprints constrain a single intended policy variable. They do not control unrecorded host load, thermal state or timing variation.'
    ])
    if any(missing.values()):
        doc.update(status='awaiting_complete_runs',missing=missing,available_arms={})
        for k,d in folders.items():
            if missing[k]:
                continue
            arm = load(d,k,snapshot)
            arm['lengths'] = lengths(arm)
            cut = 0
            while cut+TICK in arm['complete'] and cut < BUDGET*TICK:
                cut += TICK
            if cut:
                summary = summarize(arm,cut)
                summary['through_own_cutoff'] = summary.pop('through_common_cutoff')
                doc['available_arms'][k] = summary
    else:
        doc.update(compare(*(load(folders[k],k,snapshot) for k in POLICIES),snapshot))
    output = HERE/'comparison.json'
    output.write_text(json.dumps(doc,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(doc['status'],doc.get('missing',doc.get('checks')))
    if 'curve' in doc:
        print('Common confirmed ns',doc['common_confirmed_cutoff_ns'])
        print('First differences',doc['first_difference_ns'])
        print('Common end pair - rate',doc['common_end_pair_minus_rate'])
    return 0 if doc['status']=='complete' else 2


if __name__=='__main__':
    raise SystemExit(main())
