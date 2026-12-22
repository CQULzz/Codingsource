"""Offline audit of the frozen Indoor path_ticks arms. No simulator or ROS imports.

From scout_ws:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/ticks_fork.py
audit() only reads. The CLI writes the JSON, including an explicit incomplete state
when a run has not finished. Rerun after the last sweep has been sealed.
"""
from hashlib import sha256
from itertools import combinations
import json
from math import atan2, ceil, cos, dist, hypot, remainder, sin, tau
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
ROOT = WS / 'evidence/sim/path_ticks.AQnGQM55'
STUDY = WS / 'evidence/exploration/path_ticks_study/study.json'
OUT = WS / 'evidence/visual/ticks_fork.json'
N, DT, EPS = 390, 100_000_000, 1.e-8
ARMS = ('rate','approx','pair')
MESH = '0540f95a2ca1464a07fc5d41f67370e8f5364b8fcb5e69b7c10727fa2e4ddc1b'
V = ((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
     (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
TH = [atan2(y,x) for x,y in V]


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def read(path):
    return json.loads(path.read_text())


def sha(path):
    h = sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1<<20), b''):
            h.update(block)
    return h.hexdigest()


def digest(obj):
    return sha256(json.dumps(obj, sort_keys=True, allow_nan=False, separators=(',',':')).encode()).hexdigest()


def pose(r):
    return [r['x'],r['y'],r['yaw']]


def world(g):
    return [g[0]*.04,g[1]*.04,TH[g[2]],g[3]]


def same_pose(x,y):
    return dist(x[:2],y[:2]) <= EPS and abs(remainder(x[2]-y[2],tau)) <= EPS


def action(ds,da):
    if abs(ds)>EPS:
        return 'F' if ds>0 else 'R'
    if abs(da)>EPS:
        return '+' if da>0 else '-'
    return 'stop'


def motion(r):
    return [r['signed_m'],r['turn_rad']]


def leg(root, word):
    """Independently expand the frozen lattice word to signed 100 ms controls."""
    x,y,h,gear = root
    controls = []
    for cmd in word:
        check(cmd in 'FR+-', 'unexpected lattice primitive')
        if cmd in 'FR':
            dx,dy = V[h]
            gear = 1 if cmd=='F' else -1
            x,y = x+gear*dx,y+gear*dy
            k, amount, bound = 0,gear*.04*hypot(dx,dy),.06
        else:
            old = h
            h = (h + (1 if cmd=='+' else -1)) % 16
            k, amount, bound = 1,remainder(TH[h]-TH[old],tau),.12
        for j in range(ceil(abs(amount)/bound-1.e-9)):
            q = [0.,0.]
            q[k] = (1 if amount>0 else -1)*min(bound,abs(amount)-bound*j)
            controls.append(q)
    controls.append([0.,0.])  # arrival acknowledgement
    return [x,y,h,gear],controls


def validate_choice(name,n):
    c = n['exploration_choice']
    a = c['route_audit']
    menu = a['menu']
    check(c['policy']==name+'_path_ticks' and a['proposal_scope']=='common_fixed'
          and a['menu_sha256']==digest(menu) and menu['budget_ns']==150*DT
          and len(bytes.fromhex(a['evidence_sha256']))==32, 'menu/protocol binding')
    first = menu['first']
    for end,word,margin,ticks,gain in first:
        final,controls = leg(menu['root'],word)
        check(final==end and len(controls)+a['ingress_ticks']==ticks, 'first leg/ticks')
    rank = a['ranking'][c['policy']]
    check(all(c[k]==v for k,v in rank.items()), 'winner disagrees with selected route')
    order = a['ordered']
    keys = []
    for i,goal,ticks,count,follow in order:
        end,word,margin,t1,gain = first[i]
        more = 0
        if goal is not None:
            check([i,goal] in menu['proposed'] and follow and name!='rate', 'unoffered successor')
            end2,ctrl2 = leg(end,follow)
            check(end2[:3]==goal[:3], 'successor word terminal')
            more = len(ctrl2)
        else:
            check(follow is None and count==gain, 'first-only route')
        check(t1+more==ticks and 0<ticks<=150 and count>0, 'ranking budget')
        keys.append((-count*1.e9/(ticks*DT),t1,-margin,end,bool(goal)))
    check(keys==sorted(keys), 'inconsistent ranking')
    i,goal,ticks,count,follow = order[0]
    end,word,margin,t1,gain = first[i]
    check(c['index']==i and c['end']==end and c['goal'][:3]==end[:3]
          and c['next_goal']==goal and c['control_ticks']==ticks and c['predicted_union']==count
          and c['gain']==gain and c['total_ns']==ticks*DT and c['ns']==t1*DT
          and abs(c['score']+keys[0][0])<1.e-10 and same_pose(world(end),n['target']),
          'winner, score or dispatched target')
    if goal is not None:
        check(same_pose(n['successor']['target'],world(goal))
              and n['successor']['verified']==(name=='pair'), 'successor provenance')
        if name=='pair':
            check(c['continuation']=='verified' and c['next_word']==follow
                  and c['next_end']==leg(end,follow)[0], 'verified continuation')
        else:
            check(c['continuation']=='approximate_word', 'approximation provenance')
    else:
        check(n['successor'] is None and c['continuation']=='none', 'unexpected continuation')
    return a


def extract_choice(run,i,limit):
    """i is the 0-based source navigation index. Its resulting motion is tr[i+1]."""
    n, tr = run['nav'][i],run['track']
    c = n['exploration_choice']
    a = validate_choice(run['name'],n)
    menu = a['menu']
    end,word,margin,ticks,gain = menu['first'][c['index']]
    goal,follow = c['next_goal'],a['ordered'][0][4]
    predicted = None
    if goal is not None:
        derived = leg(end,follow)[0]
        predicted = dict(goal_grid=goal, goal_xyyaw=world(goal)[:3], word=follow,
                         continuation=c['continuation'],verified=n['successor']['verified'],
                         recorded_next_end=c.get('next_end'),word_end_grid=derived,
                         word_end_xyyaw_gear=world(derived), control_ticks=c['control_ticks']-ticks,
                         dispatched_as_part_of_first_leg=False)
    # End of the observed segment is the next decision stamp, or the final readback.
    path = tr[i+1:limit+1]
    arrival = next((r for r in path if r['state']=='reached' and same_pose(pose(r),world(end))),None)
    _,ctrl = leg(menu['root'],word)
    simple = not a['ingress_ticks'] and not n.get('ingress')
    mismatch = next((k for k,(u,v) in enumerate(zip(ctrl,path),1)
                     if dist(u,motion(v))>EPS),None) if simple else None
    aligned = (mismatch is None and len(path)>=len(ctrl) and
               same_pose(pose(path[len(ctrl)-1]),world(end))) if simple else None
    actual = dict(first_entity_version=i+2, last_entity_version=limit+1,
                  first_control=motion(path[0]),observed_steps=len(path),
                  last_xyyaw=pose(path[-1]),distance_m=sum(abs(r['signed_m']) for r in path),
                  dispatch_matches_first_word=n.get('word')==(n.get('ingress') or '')+word,
                  ingress=n.get('ingress',''),
                  commanded_word=n.get('word'),same_controls_through_observed_prefix=(mismatch is None if simple else None),
                  first_control_mismatch_entity_version=i+1+mismatch if mismatch else None,
                  matched_full_word_and_ack=aligned, reached=arrival is not None,
                  reached_ns=arrival['stamp_ns'] if arrival else None,
                  final_observed_gear=next((1 if r['signed_m']>0 else -1 for r in reversed(path)
                                            if abs(r['signed_m'])>EPS),None),
                  outcome='reached' if arrival else ('budget_ended' if limit==N-1 else 'superseded_or_stopped'))
    return dict(version=i+1,stamp_ns=n['stamp_ns'],decision_id=n['decision_id'],root=menu['root'],
                measured_pose=n['measured_pose'],evidence_sha256=a['evidence_sha256'],
                menu_sha256=a['menu_sha256'],menu=menu, ordered=a['ordered'],failures=a['failures'],
                attempted_pairs=a['attempted_pairs'],verified_in_budget=a['verified_in_budget'],
                continuation_trials=n.get('continuation_trials'), verified_continuations=n.get('verified_continuations'),
                ranking=a['ranking'],winner=a['ranking'][c['policy']],first_leg=dict(
                    index=c['index'],goal_grid=c['goal'],end_grid=end,end_xyyaw_gear=world(end),
                    word=word,ingress_ticks=a['ingress_ticks'],gain=gain,control_ticks=ticks,margin=margin),
                predicted_successor=predicted,execution=actual,
                next_decision=None, successor_check=None)


def link_next(run):
    choices = run['choices']
    for j,c in enumerate(choices):
        successor = c['predicted_successor']
        nxt = choices[j+1] if j+1<len(choices) else None
        if nxt:
            feedback = run['nav'][nxt['version']-1].get('last_feedback')
            c['next_decision'] = dict(version=nxt['version'],stamp_ns=nxt['stamp_ns'],
                                      first_leg=nxt['first_leg'],feedback=feedback)
        if successor is None:
            continue
        if nxt is None:
            c['successor_check'] = {'outcome':'no_next_choice_in_budget','same_goal':None,
                                    'matched_actual_execution':None}
            continue
        actual = nxt['first_leg']
        goal = successor['goal_grid']
        same_xy = goal[:2]==actual['end_grid'][:2]
        same_goal = goal[:3]==actual['end_grid'][:3]
        same_end = successor['word_end_grid']==actual['end_grid']
        same_word = successor['word']==actual['word']
        same_origin = nxt['root'][:3]==c['first_leg']['end_grid'][:3]
        aligned = c['execution']['reached'] and same_origin and same_end and same_word
        c['successor_check'] = dict(outcome=('same_word_reselected' if aligned else
            'same_goal_different_route_or_origin' if same_goal else 'different_goal_selected'),
            same_xy=same_xy,same_goal=same_goal,same_end_including_gear=same_end,
            same_word=same_word,same_origin_xyyaw=same_origin,
            matched_actual_execution=(nxt['execution']['matched_full_word_and_ack'] if aligned else False),
            next_target_reached=nxt['execution']['reached'],
            next_decision_version=nxt['version'], next_execution=nxt['execution'])


def load_arm(name, protocol, build):
    policy = name+'_path_ticks'
    d = ROOT/policy
    paths = ('cmd.json','build.json','result.json','sweep.json','audit.jsonl',
             'feedback/trajectory.jsonl','feedback/gazebo_mesh.f64')
    hashes = {k:sha(d/k) for k in paths}
    check(read(d/'build.json')==dict(build,policy=policy), 'different frozen build or policy')
    command = read(d/'cmd.json')
    check(command[:-1]==protocol['launch']+['policy:='+policy] and command[-1]=='record:='+str(d/'audit.jsonl'),
          'launch mismatch')
    result,sweep = read(d/'result.json'),read(d/'sweep.json')
    check(result['rc']==0 and result['reason']=='entity_budget' and result['entity_frames_at_stop']==N,
          'did not finish the frozen entity budget')
    check(sweep['trajectory_sha256']==hashes['feedback/trajectory.jsonl']
          and sweep['mesh_sha256']==hashes['feedback/gazebo_mesh.f64']==MESH
          and sweep['poses']==N and sweep['checked_stamp_range_ns']==[DT,N*DT], 'sweep source binding')
    tr = [json.loads(line) for line in (d/'feedback/trajectory.jsonl').read_text().splitlines()]
    check(len(tr)==N and tr[0]['source_status'] is None and same_pose(pose(tr[0]),[0.,0.,0.]), 'entity budget/origin')
    nav, rejected, choices = [],[],[]
    for i,row in enumerate(tr):
        check(row['stamp_ns']==(i+1)*DT and same_pose(pose(row),row['odom_xyyaw'])
              and len(bytes.fromhex(row['cloud_sha256']))==32, f'entity stamp / pose {i+1}')
        if not i:
            continue
        old = tr[i-1]
        n = row['source_status']
        check(n and n['version']==row['source_version']==i and
              row['nav_ack_ns']==n['plan_ns']==n['map_ns']==n['stamp_ns']==old['stamp_ns']
              and (row['source_plan_ns']==n['stamp_ns'] or (not n['ok'] and action(*motion(row))=='stop'))
              and same_pose(n['measured_pose'],pose(old)), f'controller receipt {i}')
        ds,da = motion(row)
        pred = [old['x']+ds*cos(old['yaw']),old['y']+ds*sin(old['yaw']),old['yaw']+da]
        check(same_pose(pred,pose(row)) and min(abs(ds),abs(da))<=EPS and abs(ds)<=.06+EPS and abs(da)<=.12+EPS,
              f'physical readback {i+1}')
        if max(abs(ds),abs(da))>EPS:
            check(n['ok'] and n.get('word'), f'no motion authority {i}')
        if n['ok'] and n.get('ingress'):
            check(n['word'].startswith(n['ingress']),f'ingress prefix not in full command {i}')
        if not n['ok']:
            rejected.append(dict(version=i,status=n['status'],why=n.get('why')))
            check(max(abs(ds),abs(da))<=EPS,'motion following a rejection')
        if n.get('decision_version')==i and n.get('exploration_choice') and n.get('decision_status')=='selected':
            choices.append(i-1)
        nav.append(n)
    observed = {}
    for line in (d/'audit.jsonl').read_text().splitlines():
        z = json.loads(line)
        if z['topic']=='navigation_status':
            n = z['result']
            check(n['version'] not in observed,'duplicate observer status')
            observed[n['version']] = n
    check(all(observed.get(i,n)==n for i,n in enumerate(nav,1)), 'observer and source disagree')
    run = dict(name=name,track=tr,nav=nav)
    run['choices'] = [extract_choice(run,i,limit) for i,limit in zip(choices,choices[1:]+[N-1])]
    run['selected'] = {r['version']:r for r in run['choices']}
    link_next(run)
    run['report'] = dict(policy=policy,sha256=hashes,entity_frames=len(tr),source_receipts=len(nav),
                         observer_missing=[i for i in range(1,N) if i not in observed],rejected=rejected,
                         ingress_frames=[n['version'] for n in nav if n.get('ingress')],
                         sweep_ok=sweep['ok'],selections=run['choices'],selection_versions=[i+1 for i in choices],
                         final_measured_m2=nav[-1]['measured_m2'],last_entity_xyyaw=pose(tr[-1]))
    return run


def ranked(c):
    """Identity includes the complete prediction word, not only successor XY."""
    first = c['menu']['first']
    return {digest([first[i][:2],goal,word]):
            dict(index=i,end=first[i][0],next_goal=goal,next_word=word,ticks=ticks,
                 count=count,score=count*1.e9/(ticks*DT))
            for i,goal,ticks,count,word in c['ordered']}


def comparison(a,b):
    names = [a['name'],b['name']]
    runs = (a,b)
    shared = sorted(set(a['selected']) & set(b['selected']))
    first = {}
    def event(v,x,y):
        return dict(version=v, stamp_ns=v*DT, values=dict(zip(names,(x,y))))
    def record(k,v,x,y,different=None):
        if k not in first and (x!=y if different is None else different):
            first[k] = event(v,x,y)
    for v,(u,w) in enumerate(zip(a['track'],b['track']),1):
        record('cloud_sha256',v,u['cloud_sha256'],w['cloud_sha256'])
        record('point_count',v,u['points'],w['points'])
        record('raw_pose',v,pose(u),pose(w))
        record('pose',v,pose(u),pose(w),not same_pose(pose(u),pose(w)))
        record('xy',v,pose(u)[:2],pose(w)[:2],dist(pose(u)[:2],pose(w)[:2])>EPS)
        record('yaw',v,u['yaw'],w['yaw'],abs(remainder(u['yaw']-w['yaw'],tau))>EPS)
        record('entity_action',v,action(*motion(u)),action(*motion(w)))
        record('entity_motion',v,motion(u),motion(w),dist(motion(u),motion(w))>EPS)
        record('raw_entity_motion',v,motion(u),motion(w))
    for v,(u,w) in enumerate(zip(a['nav'],b['nav']),1):
        record('new_selection',v,v in a['selected'],v in b['selected'])
        for k in ('target','measured_m2','status','ok'):
            record(k,v,u.get(k),w.get(k))
        # Frozen render_route() returns bridge["word"] + plan["word"].
        # Status.ingress describes the prefix already contained in status.word.
        commands = [r.get('word') or '' for r in (u,w)]
        record('plan_word',v,*commands)
        record('plan_ingress',v,u.get('ingress'),w.get('ingress'))
        record('plan_first_action',v,*(s[:1] or 'stop' for s in commands))
        active = [(r.get('exploration_choice') or {}).get('end') for r in (u,w)]
        record('active_end',v,*active)
    panels = []
    for v in shared:
        x,y = a['selected'][v],b['selected'][v]
        mx,my = x['menu'],y['menu']
        rx,ry = ranked(x),ranked(y)
        matching = sorted(rx.keys() & ry.keys())
        for key in ('menu_sha256','evidence_sha256'):
            record(key,v,x[key],y[key])
        for key in ('ports','proposed','first'):
            record('menu_'+key,v,mx[key],my[key])
        # Offered menus include unscored proposals in rate. Scored sets need not match.
        if set(rx)!=set(ry):
            record('scored_routes',v,*[dict(count=len(ours),
                     unique=[ours[k] for k in sorted(ours.keys()-theirs.keys())]) for ours,theirs in ((rx,ry),(ry,rx))])
        record('ordered',v,x['ordered'],y['ordered'])
        for key in matching:
            left,right = rx[key],ry[key]
            if (left['count'],left['ticks']) != (right['count'],right['ticks']):
                record('shared_route_terms',v,left,right)
            if abs(left['score']-right['score'])>1.e-10:
                record('shared_route_score',v,left,right)
        record('score',v,x['winner']['score'],y['winner']['score'],
               abs(x['winner']['score']-y['winner']['score'])>1.e-10)
        record('score_terms',v,*[[z['winner']['predicted_union'],z['winner']['control_ticks']] for z in (x,y)])
        record('winner_index',v,x['winner']['index'],y['winner']['index'])
        record('winner_route',v,x['ordered'][0],y['ordered'][0])
        record('selected_end',v,x['first_leg']['end_grid'],y['first_leg']['end_grid'])
        record('selected_first_leg',v,*[[z['first_leg']['end_grid'],z['first_leg']['word']] for z in (x,y)])
        record('successor_goal',v,x['winner']['next_goal'],y['winner']['next_goal'])
        record('successor_word',v,x['ordered'][0][4],y['ordered'][0][4])
        record('continuation_kind',v,x['winner']['continuation'],y['winner']['continuation'])
        record('selected_successor',v,x['predicted_successor'],y['predicted_successor'])
        common = dict(identical_build_and_world=True,
                      cloud_history=first.get('cloud_sha256',{}).get('version',N+1)>v,
                      pose_history=first.get('pose',{}).get('version',N+1)>v,
                      control_history=first.get('entity_motion',{}).get('version',N+1)>v,
                      cloud_at_selection=a['track'][v-1]['cloud_sha256']==b['track'][v-1]['cloud_sha256'],
                      measured_pose=x['measured_pose']==y['measured_pose'],
                      evidence_sha256=x['evidence_sha256']==y['evidence_sha256'],
                      menu_sha256=x['menu_sha256']==y['menu_sha256'], menu_content=mx==my,
                      ports=mx['ports']==my['ports'], proposals=mx['proposed']==my['proposed'],
                      first_legs=mx['first']==my['first'], same_rate_ranking=
                      x['ranking'].get('rate_path_ticks')==y['ranking'].get('rate_path_ticks'))
        panels.append(dict(version=v,stamp_ns=v*DT,common=common,comparable=all(common.values()),
                     shared_scored_routes=len(matching),scored_routes=dict(zip(names,[len(rx),len(ry)])),
                     first_leg_same=x['first_leg']==y['first_leg'], winner_score_equal=x['winner']['score']==y['winner']['score'],
                     shared_route_term_mismatches=sum((rx[t]['count'],rx[t]['ticks'])!=(ry[t]['count'],ry[t]['ticks'])
                                                      for t in matching)))
    keys = ('cloud_sha256 point_count raw_pose pose xy yaw entity_action entity_motion raw_entity_motion '
            'new_selection target measured_m2 status ok plan_word plan_ingress plan_first_action active_end menu_sha256 '
            'evidence_sha256 menu_ports menu_proposed menu_first scored_routes ordered shared_route_terms '
            'shared_route_score score score_terms winner_index winner_route selected_end selected_first_leg '
            'successor_goal successor_word continuation_kind selected_successor').split()
    for k in keys:
        first.setdefault(k,None)
    for k in ('entity_motion','entity_action','raw_entity_motion'):
        if first[k]:
            first[k]['source_version'] = first[k]['version']-1
            first[k]['source_stamp_ns'] = first[k]['stamp_ns']-DT
    prefix = {k:(first[k]['version']-1 if first[k] else N) for k in
              ('pose','xy','yaw','entity_motion','cloud_sha256','raw_pose')}
    prefix['pose_and_cloud'] = min(prefix['pose'],prefix['cloud_sha256'])
    # Anchor to actual active commands, not a later pair of same-stamp reselections.
    causal = [f['version'] for f in (first['active_end'],first['selected_first_leg'],
                                      first['plan_word'],first['new_selection']) if f]
    def snapshot(v):
        if v is None:
            return None
        matched = next((p for p in panels if p['version']==v),None)
        return dict(version=v,stamp_ns=v*DT,common=matched['common'] if matched else None,
                    comparable=bool(matched and matched['comparable']), both_selected=matched is not None,
                    choices={run['name']:run['selected'].get(v) for run in runs},
                    source_receipts={run['name']:{k:run['nav'][v-1].get(k) for k in
                        ('version','stamp_ns','measured_pose','decision_version','decision_id','status',
                         'ingress','word','target','last_feedback')} for run in runs})
    scores = [first[k]['version'] for k in ('ordered','score','scored_routes') if first[k]]
    winning = [first[k]['version'] for k in ('winner_route','selected_first_leg','selected_successor') if first[k]]
    return dict(arms=names,first=first,fork=snapshot(min(causal,default=None)),
                first_ranking_change=snapshot(min(scores,default=None)),
                first_winner_change=snapshot(min(winning,default=None)),
                common_prefix=prefix,co_selections=panels,
                same_first_legs_for_entire_budget=all(first[k] is None for k in
                    ('new_selection','active_end','selected_first_leg')),
                same_plan_words_for_entire_budget=first['plan_word'] is None,
                same_measured_motion_and_scans=(prefix['pose_and_cloud']==prefix['entity_motion']==N))


def audit():
    """Return a JSON-compatible report. Unfinished arms cannot supply comparisons."""
    frozen = read(STUDY)
    protocol = frozen['protocol']
    build = read(ROOT/'preflight.json')
    check(build['study_sha256']==sha(STUDY) and build['sources_manifest_sha256']==frozen['sources_manifest_sha256']
          and build['frame_budget']==protocol['entity_frames']==N and build['sim_tick_ns']==protocol['tick_ns']==DT
          and protocol['order']==[k+'_path_ticks' for k in ARMS] and protocol['horizon_ticks']==150,
          'frozen protocol hash / timebase')
    ready,pending,errors = {},{},{}
    for name in ARMS:
        d = ROOT/(name+'_path_ticks')
        required = ('result.json','sweep.json','feedback/trajectory.jsonl','audit.jsonl')
        missing = [k for k in required if not (d/k).is_file() or not (d/k).stat().st_size]
        if missing:
            pending[name] = missing
            continue
        try:
            ready[name] = load_arm(name,protocol,build)
        except (OSError,KeyError,IndexError,ValueError,TypeError,OverflowError) as exc:
            errors[name] = str(exc)
    pairs = {a+'-'+b:comparison(ready[a],ready[b]) for a,b in combinations(reversed(ARMS),2)
             if a in ready and b in ready}
    return dict(complete=len(ready)==len(ARMS),pending=pending,errors=errors,build=build,
                trial=str(ROOT.relative_to(WS)),arms={k:x['report'] for k,x in ready.items()},pairs=pairs,
                units=dict(stamp_ns='simulation ns',xy='map m',yaw='rad CCW from +x',grid_m=.04,
                           entity_motion=['signed_m','turn_rad'],heading_lattice_rad=TH,score='predicted cells per s',
                           score_terms=['predicted_union_cells','control_ticks'],comparison_tolerance=EPS),
                scope=[
                    'Only controller source_status from entity v+1 is attributed to plan v. Entity v carries pose and cloud v.',
                    'Plan word is the complete source_status.word, which already includes any ingress. Ingress is compared separately.',
                    'Menu, ranking and candidate comparisons use simultaneous new selections. Revalidation retains older rankings.',
                    'Menu content and SHA are recomputed. Evidence SHA and cloud SHA are recorded digests, not reconstructed sensor bytes.',
                    'Scored routes compare identities including both words. A different offered menu, ranked list and winner are distinct events.',
                    'Only the first leg is dispatched. A verified successor still requires a fresh choice. Approximate words are geometric predictions.',
                    'Successor execution means the very next selection reissued the same word and end including gear from the same pose, with actual controls and acknowledgement checked.',
                    'Null first difference means none observed in the compared scope. See co_selections for its denominator. Unfinished arms are omitted.',
                    'Single scene and one run per arm. No causal inference after histories separate.'])


if __name__=='__main__':
    report = audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print(OUT,'complete',report['complete'],'pending',list(report['pending']),'errors',report['errors'])
    if report['errors']:
        raise SystemExit(1)
