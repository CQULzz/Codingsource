"""Read-only seal audit for Garage's four ordered 10 m arms.

From scout_ws: python3 -B tools/inspect_scout/grade_seal.py
Exit 0 means the archive is complete and consistent, 2 pending, 1 inconsistent.
No output files. No ROS, simulator, planning, GPU or third-party imports.
"""
from collections import Counter
from datetime import datetime, timedelta
from hashlib import sha256
import json
from math import ceil, dist, hypot, isfinite, remainder, tau
from pathlib import Path
import shlex
import struct

if __package__:
    from . import grade_run as grade
else:
    import grade_run as grade


ROOT, NEW, WS = grade.ROOT, grade.NEW, grade.ROOT.parents[1]
ORDER = ('grade10_down_progress_01','grade10_down_probe_01',
         'grade10_up_progress_01','grade10_up_probe_01')
CHECKS = NEW/'pinned_checks'
EXPERIMENT = WS/'experiments/garage'
TABLE = Path('/mnt/data/lzz/Scout_project/home/lzz/Documents/Codex/2026-12-13/'
             'a-b-top1-top6-3/work/night_1215/env/qcap_in_q2/scenario/rays.bin')
LIMITS = dict(origin_m=2e-5,direction_rad=3e-5,wire_length_m=1e-5,first_hit_m=.002,wire_first_hit_m=.002)
EXTRA = ('protocol_check.json','timing.json')
RELEASE_KEYS = ('run','reason','frames','at_final_goal','pids_started_and_finished_cleanly',
                'process_log_sha256','run_sha256','finish_sha256')
check,read,digest = grade.check,grade.read,grade.digest
ERRORS = (ValueError,KeyError,TypeError,OSError,IndexError,OverflowError,EOFError,struct.error)


def utc(s):
    d = datetime.fromisoformat(s)
    check(d.utcoffset()==timedelta(0),'expected UTC receipt')
    return d


def freeze():
    """Verify frozen record identities without importing the recorded programs."""
    brief = grade.protocol()
    plan,meta,hand,pinned = (read(NEW/k) for k in
                             ('four_arm_plan.json','manifest.json','cpu_handoff.json','pinned/identity.json'))
    summary = read(CHECKS/'summary.json')
    check(tuple(brief['arms'])==ORDER and [a['order'] for a in plan['arms']]==[1,2,3,4]
          and plan['working_directory']==str(WS) and WS/plan['release_file']==NEW/'released.json'
          and digest(EXPERIMENT/'study_release.py')==plan['study_checker_sha256'],'plan order or release checker')
    check(hand['ok'] and hand['cpu_only'] and hand['checked_before_execution'] and not hand['gpu_started']
          and hand['new_closed_loops']==0 and meta['ok'] and summary['ok']
          and digest(CHECKS/'summary.json')==hand['pinned_preparations_sha256']
          and summary['commit']==hand['pinned_commit']==pinned['revision']
          and summary['identity_sha256']==plan['identity_sha256']
          and summary['protocol_sha256']==plan['protocol_sha256'],'frozen handoff')
    for key,h in hand['verifier_sha256'].items():
        data=(EXPERIMENT/key).read_bytes()
        if key=='README.md':
            # The subsequent study appends its own section. Authenticate the
            # exact historical document, without binding unrelated new prose.
            check(len(data)>=30615 and sha256(data[:30615]).hexdigest()==h,'historical README prefix drift')
            brief['verifier_document_bytes_checked']=30615
        else:
            check(sha256(data).hexdigest()==h,'verifier drift '+key)
    check(set(summary['results'])=={a['preflight'] for a in plan['arms']}|{'default_display.json'},
          'pinned preflight coverage')
    for filename,entry in summary['results'].items():
        check(entry['all_fields_equal_after_path_mapping'] and digest(CHECKS/filename)==entry['sha256'],
              'pinned preflight hash '+filename)
    # Compare all prepared fields, allowing only the pinned Python package paths to differ.
    for arm in plan['arms']:
        name,key = arm['run'],arm['preflight']
        case,overlay = read(NEW/key),read(CHECKS/key)
        direction,profile = name.split('_')[1:3]
        original,private = case.pop('source_sha256'),overlay.pop('source_sha256')
        mapped = {}
        for filename,h in original.items():
            parts = Path(filename).parts
            python_file = '/'.join(parts[-2:])
            if len(parts)==4 and parts[0]=='src' and parts[1]==parts[2] and python_file in pinned['files']:
                check(pinned['files'][python_file]==h,'pinned module hash '+filename)
                filename = str((NEW/'pinned'/python_file).relative_to(WS))
            mapped[filename] = h
        params = case['planner_parameters']
        check(key==direction+'_'+profile+'.json' and case==overlay and original==meta['runtime_files_sha256']
              and mapped==private and len(private)==summary['results'][key]['files']==47
              and case['assets_sha256']==meta['assets_sha256'] and params['prefix_profile']==profile
              and params['mode']=='navigation' and params['policy']=='pair' and params['frame_id']=='map'
              and params['sim_prior'] and params['use_sim_time'] and params['default_goal']==case['arguments']['goal'],
              'preflight settings '+name)
    brief.update(study_checker_sha256=plan['study_checker_sha256'],verifier_sha256=hand['verifier_sha256'],
                 pinned_preparations_sha256=hand['pinned_preparations_sha256'],files_per_arm=47)
    return brief,plan


def calibration():
    data = TABLE.read_bytes()
    check(sha256(data).hexdigest()==read(NEW/'manifest.json')['assets_sha256']['rays'],'beam table hash')
    result = {}
    for i,ns in struct.iter_unpack('<II48x',data):
        check(0<=i<57600 and i not in result and 0<=ns<grade.TICK,'beam calibration entries')
        result[i] = ns
    return result


def geometry(traj,arm,offsets):
    """Recheck recorded flags, sample identities and extents. Do not recast rays."""
    sweep,beams = arm['sweep'],arm['beams']
    env,ground = sweep['envelope'],sweep['ground']
    check(sweep['triangles']==84313 and env['length_m']==.93 and env['width_m']==.70
          and env['z_m']==[.005,1.] and ground['tolerance_m']==.02 and ground['max_probe_step_m']==.015,
          'sweep geometry changed')
    check(beams['limits']==LIMITS and set(beams['max_finite_errors'])==set(LIMITS),'beam limits')
    modes = Counter()
    sampled_offsets = []
    intervals,max_wire = 0,0.
    for i,row in enumerate(traj):
        prev = traj[max(i-1,0)]
        dx = dist([row[k] for k in 'xyz'],[prev[k] for k in 'xyz'])
        yaw = abs(remainder(row['yaw']-prev['yaw'],tau))
        angle = yaw+abs(row['roll']-prev['roll'])+abs(row['pitch']-prev['pitch'])
        if i:
            intervals += max(1,ceil((dx+hypot(.465,.35,1.)*angle)/.015))
        check(not (dx>2e-7 and yaw>2e-7),'unexpected simultaneous pivot and translation')
        modes['pivot' if yaw>2e-7 else 'travel' if dx>2e-7 else 'static'] += 9
        hits = row['beams']
        label = f'v{i+1} beam evidence'
        check(len(hits)==9 and all(len(h)==9 and all(type(x) in (int,float) and isfinite(x) for x in h)
                                  for h in hits) and len({h[3] for h in hits})==9,label)
        for h in hits:
            check(type(h[3]) is int and type(h[4]) is int and offsets.get(h[3])==h[4] and .2<=h[8]<=15.,label)
            sampled_offsets.append(h[4])
            max_wire = max(max_wire,abs(dist(h[:3],h[5:8])-h[8]))
    check(beams['hits_by_motion']==modes and beams['checked_hits']==9*len(traj)
          and beams['offset_span_ns']==[min(sampled_offsets),max(sampled_offsets)]
          and abs(max_wire-beams['max_finite_errors']['wire_length_m'])<1e-12,'beam sample extent or range')
    bad = beams['flagged_hits']
    check(0<=bad<=len(sampled_offsets) and beams['ok']==(bad==0)
          and bool(beams['flags'])==bool(bad) and len(beams['first_flags'])==min(8,bad)
          and all(0<n<=bad for n in beams['flags'].values())
          and all(isfinite(x) and 0<=x and (x<=LIMITS[k] or beams['flags'].get(k,0)>0)
                  for k,x in beams['max_finite_errors'].items()),'inconsistent beam flags')
    collisions,missing,flags = env['flagged_intervals'],ground['missing'],ground['height_flags']
    n = (intervals+1)*12
    check(intervals==env['intervals'] and ground['probes']==n and 0<=collisions<=intervals
          and 0<=missing<=n and 0<=flags<=n-missing and sweep['ok']==(collisions==missing==flags==0)
          and ('envelope' in sweep['first_flags'])==bool(collisions)
          and ('ground' in sweep['first_flags'])==bool(missing or flags),'inconsistent sweep coverage or flags')
    if missing<n:
        lo,hi = ground['min_dz_m'],ground['max_dz_m']
        check(isfinite(lo) and isfinite(hi) and lo<=hi and (max(abs(lo),abs(hi))>.02)==bool(flags),
              'ground extrema vs flags')
    return dict(checked_hits=len(sampled_offsets),hits_by_motion=dict(modes),sweep_intervals=intervals,
                ground_probes=n,flagged_hits=bad,flagged_intervals=collisions,ground_missing=missing,
                ground_height_flags=flags,geometry_clear=bool(beams['ok'] and sweep['ok']))


def close_pose(a,b):
    return a is not None and dist(a[:2],b[:2])<1e-6 and abs(remainder(a[2]-b[2],tau))<1e-6


def milestones(arm):
    """Distinguish a plan, subsequent feedback, translation and the terminal acknowledgement."""
    frames = arm['frames']
    plans,moves,translations,arrivals = [],[],[],[]
    for i,r in enumerate(frames):
        if r['at_final_goal']:
            check(r['ok'] and not r['intermediate'] and not r['word'] and r['remaining_goal_m']<1e-5
                  and abs(remainder(r['yaw']-r['requested_goal'][2],tau))<1e-5,'arrival receipt')
            arrivals.append(r['stamp_ns'])
        elif r['ok'] and not r['intermediate'] and close_pose(r['planned_end'],r['requested_goal']):
            check(r['path_poses']>1 and r['word'],'empty full route')
            plans.append(r['stamp_ns'])
            if i+1<len(frames):
                q = frames[i+1]
                if q['signed_m'] or q['turn_rad']:
                    moves.append(q['stamp_ns'])
                if q['signed_m']:
                    translations.append(q['stamp_ns'])
    check(arrivals==([frames[-1]['stamp_ns']] if arm['checks']['arrived'] else [])
          and arm['finish']['at_final_goal']==bool(arrivals),'end state vs goal marker')
    first = lambda values: values[0] if values else None
    return dict(first_full_plan_ns=first(plans),first_motion_on_full_plan_ns=first(moves),
                first_translation_on_full_plan_ns=first(translations),arrival_ns=first(arrivals),
                full_plan_frames=len(plans),full_plan_motion_steps=len(moves),
                full_plan_translation_steps=len(translations))


def verify_arm(spec,arm,offsets):
    name = spec['run']
    root = ROOT/name
    seal = read(root/'protocol_check.json')
    info = seal['profile_check']
    h = arm['input_sha256']
    console = NEW/(name+'.console.log')
    for file in EXTRA:
        h[file] = digest(root/file)
    h_console = digest(console)
    text = console.read_text()
    header,_ = json.JSONDecoder().raw_decode(text)
    check(header['ok'] and header['pinned'] and header['files']==47
          and header['manifest_sha256']==read(NEW/'four_arm_plan.json')['protocol_sha256']
          and text.count('GARAGE_OUTPUT '+str(root)+'\n')==1 and text.count((root/'process.log').read_text())==1,
          'console preflight or process log')
    n = len(arm['frames'])
    f = arm['finish']
    expected = dict(run=name,reason=f['reason'],frames=n,at_final_goal=f['at_final_goal'],
                    pids_started_and_finished_cleanly=arm['pids_started_and_finished_cleanly'],
                    process_log_sha256=h['process.log'],run_sha256=h['run.json'],finish_sha256=h['finish.log'])
    check(seal['returncode']==0 and seal['command']==shlex.split(spec['command'])
          and all(seal[k]==v for k,v in expected.items()) and info['run']==name and info['frames']==n
          and info['matches_preparation'] and info['direction']==arm['direction'] and info['prefix_profile']==arm['profile']
          and info['run_sha256']==h['run.json'] and info['navigation_sha256']==h['navigation.jsonl'],
          'run command or close record')
    manifest = read(root/'run.json')
    check(manifest['code_sha256']==read(CHECKS/spec['preflight'])['source_sha256'],'deployed 47 files')
    timing = read(root/'timing.json')
    check(timing['input_sha256']==dict(perception_log=h['process.log'],navigation_jsonl=h['navigation.jsonl'])
          and timing['frames']==n and timing['profile']==arm['perception'] and len(timing['events'])==n
          and all(event[:2]==[r['stamp_ns'],r['points']] for event,r in zip(timing['events'],arm['frames'])),
          'timing archive or sensor stamps')
    with (root/'trajectory.jsonl').open() as stream:
        traj = list(map(json.loads,stream))
    stamps = [r['wall_ns'] for r in traj]
    check(utc(seal['started_utc']).timestamp()<=stamps[0]/1e9<=stamps[-1]/1e9<=utc(seal['finished_utc']).timestamp()
          and all(a<b for a,b in zip(stamps,stamps[1:])),'wall time outside run or reordered')
    with (root/'navigation.jsonl').open() as stream:
        nav = [r['result'] for r in map(json.loads,stream) if r['topic']=='navigation_status']
    check(len(nav)==n and all(v['version']==i and v.get('update_profile','full')=='full'
                              for i,v in enumerate(nav,1)),'navigation version order or update profile')
    for filename,field in (('direction.json','raw_sha256'),('lane.json','hashes')):
        if (root/filename).is_file():
            doc, = read(root/filename)['runs']
            check(Path(doc['run']).name==name and doc['frames']==n
                  and all(h[k]==v for k,v in doc[field].items()),'derived archive '+filename)
            h[filename] = digest(root/filename)
    checks = geometry(traj,arm,offsets)
    arm['checks'].update(milestones(arm),**checks)
    check(all(digest(root/k)==v for k,v in h.items()) and digest(console)==h_console,'archive changed while reading')
    return dict(order=spec['order'],started_utc=seal['started_utc'],finished_utc=seal['finished_utc'],
                release_fields=expected,console_sha256=h_console,protocol_check_sha256=h['protocol_check.json'],
                geometry=checks)


def sequence(arms):
    ids = [k for k in ORDER if k in arms]
    for a,b in zip(ids,ids[1:]):
        check(utc(arms[a]['finished_utc'])<=utc(arms[b]['started_utc']),f'out of order or overlapping {a}, {b}')
    return ids


def match_release(report,arms):
    check(report['domain']==79 and report['ROS_LOCALHOST_ONLY']==1 and report['GPU_use_released'] is True
          and report['lock_available'] is True and report['plan_sha256']==grade.PLAN_SHA
          and [r['run'] for r in report['runs']]==list(ORDER),'release flags, duplicate, order or coverage')
    observed = utc(report['observed_utc'])
    for name,r in zip(ORDER,report['runs'],strict=True):
        if name in arms:
            check({k:r[k] for k in RELEASE_KEYS}==arms[name]['release_fields']
                  and utc(arms[name]['finished_utc'])<=observed,'release binding '+name)


def audit():
    """Return the grade_run schema plus a strict seal. Never infer a missing receipt."""
    brief,plan = freeze()
    offsets = calibration()
    runs = {name:grade.load(name) for name in grade.HISTORICAL}
    old = grade.release(ROOT/'grade10_up_01/released.json',runs,True)
    pending,invalid,closed,comparisons = {},{},{},{}
    for spec in plan['arms']:
        name = spec['run']
        root = ROOT/name
        paths = [root/k for k in grade.FILES+EXTRA]+[NEW/(name+'.console.log')]
        absent = [str(p.relative_to(ROOT)) for p in paths if not p.is_file() or not p.stat().st_size]
        if absent:
            pending[name] = dict(status='incomplete_archive' if root.is_dir() else 'plan_only',missing=absent)
            continue
        try:
            arm = grade.load(name)
            closed[name] = verify_arm(spec,arm,offsets)
            runs[name] = arm
        except ERRORS as exc:
            invalid[name] = str(exc)
    release = None
    path = NEW/'released.json'
    try:
        sequence(closed)
        if path.is_file():
            receipt = read(path)
            match_release(receipt,closed)
            if len(closed)==4:
                release = grade.release(path,runs,False)
                check(read(path)==receipt,'release changed while reading')
    except ERRORS as exc:
        invalid['order_or_release'] = str(exc)
    complete = not pending and not invalid and len(closed)==4 and release is not None
    if complete:
        for direction in ('down','up'):
            original,progress,probe = (f'grade10_{direction}{s}_01' for s in ('','_progress','_probe'))
            for a,b in ((original,progress),(progress,probe),(original,probe)):
                comparisons[a+' vs '+b] = grade.compare(runs[a],runs[b])
    return dict(complete=complete,runs=runs,pending=pending,invalid=invalid,plan=brief,comparisons=comparisons,
                historical_release=old,four_arm_release=release,tick_ns=grade.TICK,prior_cells=grade.PRIOR,
                seal=dict(order=list(ORDER),checked=closed,release_pending=not path.is_file(),
                          geometry_clear=all(s['geometry']['geometry_clear'] for s in closed.values()) if complete else None),
                scope='complete 仅指四组按序封存、校验记录一致且已核对释放回执。任务到达与几何异常单独报告。'
                      '只读核验归档，每帧 9 个采样光束，核对标定偏移、线长、扫体分段、轮地抽样与异常，'
                      '未重新求交。完整路线、下一帧实动、平移和终点回执分列。')


if __name__=='__main__':
    report = audit()
    print(json.dumps(dict(complete=report['complete'],checked=list(report['seal']['checked']),
                          pending=list(report['pending']),invalid=report['invalid'],
                          release_pending=report['seal']['release_pending']),ensure_ascii=False))
    raise SystemExit(1 if report['invalid'] else 0 if report['complete'] else 2)
