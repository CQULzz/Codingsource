"""Compare the first diverging decision of the two frozen 39 s runs, offline.

From scout_ws:
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B tools/inspect_scout/policy_branch.py
"""
import json
from collections import defaultdict
from math import atan2, cos, degrees, dist, pi, sin
from itertools import groupby
from draw import Page, WS, OUT, INK, MUTED, TRACK, ACCENT, S, require, sha

RUNS = ('rate', 'pair')
FILES = ('build.json', 'cmd.json', 'result.json', 'sweep.json', 'trajectory.jsonl', 'audit.jsonl')
DIRECTIONS = (
    (1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1),
    (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1))
HEADINGS = [atan2(y, x) for x,y in DIRECTIONS]
TICK = 100_000_000
EPS = 1e-8
VIOLET, AMBER = '#6150A8', '#AD4D00'


def pose(r):
    return [r['x'], r['y'], r['yaw']]


def angle(t):
    return atan2(sin(t), cos(t))


def same(p, q):
    return dist(p[:2], q[:2]) < EPS and abs(angle(p[2]-q[2])) < EPS


def sign(x):
    return (x > 0) - (x < 0)


def decode(end):
    x, y, h, gear = end
    require(0 <= h < len(HEADINGS) and gear in (None, 0, 1, -1), 'end state')
    return [x*S, y*S, HEADINGS[h], gear]


def strip_event(e):
    return {k: v for k, v in e.items() if k != 'received_ns'}


def load(policy):
    folder = WS/'evidence/sim'/f'indoor_explorelongrviz{policy}39'
    hashes = {f: sha(folder/f) for f in FILES}
    build, cmd, result, sweep = [json.loads((folder/f).read_text()) for f in FILES[:4]]
    require(build['policy'] == policy and build['frame_budget'] == 390
            and build['sim_tick_ns'] == TICK, 'wrong policy / budget')
    require(cmd[3:8] == ['exploration.launch.py', 'scene:=indoor', 'rviz:=true',
                         'variance_profile:=cmu', f'policy:={policy}'], 'wrong launch')
    require(result['rc'] == 0 and result['reason'] == '39 s entity budget reached', 'incomplete run')
    require(sweep['poses'] == 390 and sweep['checked_stamp_range_ns'] == [TICK, 390*TICK]
            and sweep['trajectory_sha256'] == hashes['trajectory.jsonl'], 'sweep not bound to trajectory')
    tr = [json.loads(s) for s in (folder/'trajectory.jsonl').read_text().splitlines()]
    rows, status = defaultdict(list), defaultdict(list)
    for line in (folder/'audit.jsonl').read_text().splitlines():
        r = json.loads(line)
        rows[r['topic']].append(r)
        if r['topic'] == 'execution_status':
            status[r['result']['stamp_ns']].append(r['result'])
    nav = [r['result'] for r in rows['navigation_status']]
    require(len(tr) == 390 and len(nav) == 389, 'unpaired observations / plans')
    for name in ('odom', 'points', 'ht', 'path', 'goal'):
        count = 390 if name in ('odom', 'points') else 389
        require([r['stamp_ns'] for r in rows[name]] == [j*TICK for j in range(1, count+1)]
                and all(r['frame'] == 'map' for r in rows[name]), f'{name} stamps/frame')
    incomplete_status, decisions = [], []
    for i, a in enumerate(tr):
        ns = (i+1)*TICK
        od = rows['odom'][i]
        require(a['stamp_ns'] == ns and same(a['odom_xyyaw'], pose(a))
                and same(od['xyz'][:2]+[od['yaw']], pose(a)) and abs(od['xyz'][2]-a['z']) < EPS
                and rows['points'][i]['points'] == a['points']
                and len(bytes.fromhex(a['cloud_sha256'])) == 32, f'pose/cloud {ns}')
        if i:
            previous = nav[i-1]
            require(a['nav_ack_ns'] == a['source_plan_ns'] == previous['stamp_ns']
                    and a['source_version'] == previous['version'], f'bad acknowledgement {ns}')
            require(abs(dist(pose(tr[i-1])[:2], pose(a)[:2])-abs(a['signed_m'])) < EPS
                    and abs(angle(a['yaw']-tr[i-1]['yaw']-a['turn_rad'])) < EPS, f'motion {ns}')
        matched = [s for s in status[ns] if s['sync_nav'] and s['nav_ack_ns'] == a['nav_ack_ns']
                   and same(s['entity_xyyaw'], pose(a))]
        require(matched, f'missing execution state / ack {ns}')
        # A new path can be accepted at the same entity stamp as the previous step.
        if not any(s['path_stamp_ns'] == a['source_plan_ns'] and s.get('source_version') == a['source_version']
                   and s['state'] == a['state'] and s['reason'] == a['reason'] for s in matched):
            incomplete_status.append({'stamp_ns': ns, 'available': matched})
        if i == len(nav):
            continue
        n, path, goal, ht = (nav[i], rows['path'][i], rows['goal'][i], rows['ht'][i])
        require(n['stamp_ns'] == n['plan_ns'] == n['map_ns'] == ns and n['version'] == i+1
                and n['ok'] and same(n['measured_pose'], pose(a)) and ht['resolution'] == S
                and n['measured_pose'][3] == sign(a['signed_m']), f'nav state {ns}')
        require(same(path['start'][:2]+[path['start_yaw']], pose(a))
                and same(path['end'][:2]+[path['end_yaw']], n['target'])
                and same(goal['xyz'][:2]+[goal['yaw']], n['target'])
                and path['poses'] == n['path_poses'], f'path/goal mismatch {ns}')
        if not i or n['decision_id'] != nav[i-1]['decision_id']:
            decisions.append(i)
            c = n['exploration_choice']
            require(n['decision_version'] == n['version'] and n['decision_status'] == 'selected'
                    and c['policy'] == policy and same(decode(c['end']), n['target'])
                    and c['goal'][:3] == c['end'][:3], f'selection {ns}')
        else:
            require(same(n['target'], nav[i-1]['target']), 'goal changed inside decision')
    require(all(sha(folder/f) == hashes[f] for f in FILES), 'files changed during read')
    audit = {'folder': str(folder.relative_to(WS)), 'sha256': hashes, 'build': build,
             'cmd': cmd, 'result': result, 'sweep': sweep, 'topic_counts': {k: len(v) for k, v in rows.items()},
             'entity_stamps': len(tr), 'navigation_stamps': len(nav), 'acknowledged_steps': len(tr)-1,
             'execution_pose_and_ack_matches': len(tr), 'missing_previous_plan_status': incomplete_status,
             'selection_versions': [nav[i]['version'] for i in decisions]}
    return {'tr': tr, 'nav': nav, 'rows': rows, 'decisions': decisions, 'audit': audit}


def receipt(run, i):
    r, n = run['tr'][i], run['nav'][i]
    return {**{k: r[k] for k in ('stamp_ns', 'source_version', 'source_plan_ns', 'nav_ack_ns', 'state',
                                 'reason', 'turn_rad', 'signed_m', 'cloud_sha256', 'points')},
            'entity_xyyaw': pose(r), 'measured_pose': n['measured_pose'], 'gear_source': n['gear_source'],
            'target_xyyaw': n['target'], 'word_first': n['word'][:1], 'measured_m2': n['measured_m2']}


def segment(run, i):
    nav, tr = run['nav'], run['tr']
    j = next(v for v in run['decisions'] if v > i)
    n, arrived, c = nav[i], nav[j], nav[i]['exploration_choice']
    fb = arrived['last_feedback']
    require(fb['decision_id'] == n['decision_id'] and fb['version'] == nav[j-1]['version']
            and fb['goal_xy'] == c['end'][:2] and fb['outcome'] == 'reached'
            and tr[j]['state'] == 'reached' and tr[j]['reason'] == 'all_waypoints'
            and same(pose(tr[j]), n['target']), 'unconfirmed arrival')
    require(not any(tr[i]['stamp_ns'] <= s['stamp_ns'] <= tr[j]['stamp_ns']
                    for s in run['audit']['missing_previous_plan_status']), 'missing receipt in segment')
    moving = [k for k in range(i+1, j+1) if tr[k]['signed_m']]
    last = moving[-1]
    require(sign(tr[last]['signed_m']) == c['end'][3], 'arrival gear differs')
    return {'decision_id': n['decision_id'], 'version': n['version'], 'stamp_ns': n['stamp_ns'],
            'end_xyyaw_gear': decode(c['end']), 'choice': c, 'word': n['word'], 'successor': n['successor'],
            'continuation_trials': n['continuation_trials'], 'verified_continuations': n['verified_continuations'],
            'published_path': strip_event(run['rows']['path'][i]), 'first_displacement': receipt(run, moving[0]),
            'last_displacement': receipt(run, last), 'arrival': receipt(run, j), 'feedback': fb,
            'arrival_version': arrived['version'], 'entity_distance_m': sum(abs(tr[k]['signed_m']) for k in moving)}


def expand(root, word, expected):
    """Reconstruct discrete lattice primitives. Do not shortcut turns or retraced legs."""
    x, y, h, g = root
    states, moves, length = [root], [], 0.
    for cmd in word:
        if cmd in '+-':
            h = (h + (1 if cmd == '+' else -1)) % len(DIRECTIONS)
        else:
            require(cmd in 'FR', 'unrecognised lattice primitive')
            g = 1 if cmd == 'F' else -1
            dx, dy = DIRECTIONS[h]
            x, y = x+g*dx, y+g*dy
            length += dist((0,0),(dx,dy))*S
            moves.append([x,y,h,g])
        states.append([x,y,h,g])
    require(states[-1] == expected, 'word terminal state including gear')
    return {'start_grid': root, 'end_grid': expected, 'word': word, 'poses': len(states),
            'runs': [[k, len(list(group))] for k,group in groupby(word)],
            'length_m': length, 'grid_states': states, 'translations': moves}


def published(run, seg):
    """Match the logged plan summary, then match every entity substep in order."""
    i, j = seg['version']-1, seg['arrival_version']-1
    n, path = run['nav'][i], seg['published_path']
    proof = expand(n['grid_root'], n['word'], seg['choice']['end'])
    require(same(decode(proof['start_grid']), n['measured_pose'])
            and same(decode(proof['end_grid']), n['target'])
            and proof['poses'] == path['poses'] == n['path_poses']
            and abs(proof['length_m']-path['length_xy_m']) < EPS
            and abs(proof['length_m']-n['path_m']) < 5.1e-6, 'published path summary')
    k, hits = 0, []
    states = [decode(v) for v in proof['grid_states']]
    for r in run['tr'][i+1:j+1]:
        q = pose(r)
        if k == len(n['word']):
            require(same(q,states[-1]) and not r['turn_rad'] and not r['signed_m'], 'extra action')
            continue
        start, end = states[k], states[k+1]
        cmd = n['word'][k]
        if cmd in 'FR':
            require(not r['turn_rad'] and sign(r['signed_m']) == end[3]
                    and abs(angle(q[2]-end[2])) < EPS
                    and abs(dist(start[:2],q[:2])+dist(q[:2],end[:2])-dist(start[:2],end[:2])) < EPS,
                    'entity off translation')
        else:
            require(not r['signed_m'] and dist(start[:2],q[:2]) < EPS
                    and sign(r['turn_rad']) == (1 if cmd=='+' else -1)
                    and abs(abs(angle(q[2]-start[2]))+abs(angle(end[2]-q[2]))-abs(angle(end[2]-start[2]))) < EPS,
                    'entity off turn')
        if same(q,end):
            k += 1
            hits.append(r['stamp_ns'])
    require(k == len(n['word']) and abs(seg['entity_distance_m']-proof['length_m']) < EPS, 'incomplete execution')
    proof.update({'published': True, 'path_summary_matches': True, 'entity_steps_checked': j-i,
                  'primitive_completion_ns': hits, 'execution_matches_in_order': True})
    return proof


def plans(a,b,rate,pair,next_actual):
    left, right, actual = published(a,rate), published(b,pair), published(b,next_actual)
    candidate = expand(right['end_grid'],pair['choice']['next_word'],pair['choice']['next_end'])
    candidate.update({'published': False, 'source': 'exploration_choice.next_word',
                      'scope': 'Planner-verified successor only. No separate Path summary or entity execution.'})
    lhs, rhs = left['translations'], right['translations']+candidate['translations']
    require(len(lhs)==len(rhs) and all(u[:2]==v[:2] and (u[2]-v[2])%16 == 8 and u[3]==-v[3]
                                      for u,v in zip(lhs,rhs)), 'translation geometry and gears')
    require(abs(left['length_m']-right['length_m']-candidate['length_m']) < EPS, 'plan length')
    require(all(not same(n['target'],decode(candidate['end_grid'])) for n in b['nav'][pair['version']-1:]),
            'successor was selected later')
    return {'rate_selected': left, 'pair_selected': right, 'pair_predicted_only': candidate,
            'pair_reselected': actual, 'equal_ordered_translation_endpoints': len(lhs),
            'opposite_heading_and_gear_on_each_translation': True,
            'scope': 'Only v62 rate vs v62 pair first plus predicted successor. Equal XY sequence excludes stationary turns and timestamps.'}


def compare(data):
    a, b = [data[p] for p in RUNS]
    require(a['audit']['sweep']['mesh_sha256'] == b['audit']['sweep']['mesh_sha256']
            and all(a['audit']['build'][k] == b['audit']['build'][k]
                    for k in a['audit']['build'] if k != 'policy'), 'unmatched build or scene')
    def first(source, key):
        return next(i for i, (u, v) in enumerate(zip(a[source], b[source])) if key(u) != key(v))
    diff = {key: first('nav', func) for key, func in {
        'target': lambda r: r['target'], 'plan_first_action': lambda r: r['word'][:1],
        'plan_word': lambda r: r['word'], 'measured_m2': lambda r: r['measured_m2']}.items()}
    diff.update({k: first('tr', lambda r: r[k]) for k in ('yaw', 'turn_rad', 'signed_m', 'cloud_sha256', 'points', 'x', 'y')})
    diff['xy'] = min(diff['x'], diff['y'])
    diff['entity_motion'] = min(diff['signed_m'], diff['turn_rad'])
    common = min(diff['xy'], diff['yaw'], diff['cloud_sha256'])-1
    i = diff['target']
    require(i == diff['plan_first_action'] == diff['plan_word'] == common
            and diff['yaw'] == diff['turn_rad'] == diff['cloud_sha256'] == i+1
            and diff['xy'] == diff['signed_m'] > i+1, 'unexpected temporal ordering')
    require(a['decisions'][:4] == b['decisions'][:4] and a['decisions'][3] == i
            and all(a['nav'][k]['exploration_choice']['end'] == b['nav'][k]['exploration_choice']['end']
                    for k in a['decisions'][:3]), 'different prefix')
    require(all(strip_event(u) == strip_event(v)
                for u,v in zip(a['rows']['ht'][:i+1], b['rows']['ht'][:i+1])), 'different ht summary prefix')
    rate, pair = [segment(run, i) for run in (a, b)]
    next_actual = segment(b, pair['arrival_version']-1)
    menu = pair['choice']['same_menu']
    require(all(rate['choice']['same_menu'][k] == menu[k] for k in
                ('rate_end', 'approx_end', 'approx_next', 'rate_score', 'approx_score')), 'different counterfactuals')
    require(menu['rate_end'] == rate['choice']['end'] and menu['approx_end'] == pair['choice']['end']
            and menu['approx_next'] == pair['choice']['next_goal']
            and menu['first_diff_rate'] and not menu['first_diff_approx'], 'unexpected ranking')
    successor = decode(pair['choice']['next_end'])
    require(pair['successor']['verified'] and pair['choice']['continuation'] == 'verified'
            and pair['choice']['next_goal'][:3] == pair['choice']['next_end'][:3]
            and same(successor, pair['successor']['target']), 'invalid successor')
    p, q = rate['end_xyyaw_gear'], next_actual['end_xyyaw_gear']
    require(p[:2] == successor[:2] and abs(abs(angle(p[2]-successor[2])) - pi) < EPS
            and p[3] == -successor[3] and q[:2] != successor[:2], 'different pose comparison')
    require(rate['word'][0] == '-' and pair['word'][0] == '+'
            and a['tr'][i+1]['turn_rad'] < 0 < b['tr'][i+1]['turn_rad'], 'turn signs')
    return {
        'reconstruction': plans(a,b,rate,pair,next_actual),
        'inputs': {p: data[p]['audit'] for p in RUNS},
        'units': 'Simulation stamps in ns, coordinates in map metres, yaw in radians CCW from +x. Grid step 0.04 m.',
        'gear': 'end[3] = terminal translation gear (+1 forward, -1 reverse). measured_pose[3] = 0 if unknown.',
        'heading_table_rad': HEADINGS, 'common_observations': common+1,
        'common_selected_ends': [a['nav'][k]['exploration_choice']['end'] for k in a['decisions'][:3]],
        'last_common_view': {p: receipt(data[p], common) for p in RUNS},
        'first_difference_ns': {k: a['tr'][v]['stamp_ns'] for k,v in diff.items()},
        'event_receipts': {str(a['tr'][j]['stamp_ns']): {p: receipt(data[p], j) for p in RUNS}
                           for j in sorted(set(diff.values()) | {common})},
        'rate': rate, 'pair': pair, 'pair_next_selected': next_actual,
        'same_menu': {'rate_end_xyyaw_gear': decode(menu['rate_end']),
                      'approx_end_xyyaw_gear': decode(menu['approx_end']),
                      'approx_next_xyyaw_gear': decode(menu['approx_next']),
                      'verified_pair_next_xyyaw_gear': successor,
                      'rate_vs_verified_next_yaw_gap_deg': abs(degrees(angle(p[2]-successor[2]))),
                      'verified_next_vs_actual_next_xy_gap_m': dist(successor[:2], q[:2]),
                      'verified_next_vs_actual_next_yaw_gap_deg': abs(degrees(angle(successor[2]-q[2])))},
        'limits': ['Logged cloud digests and ht summaries agree through the branch, not a byte comparison of full maps.',
                   'Solid lines join entity coordinates. Dashed line decodes the logged candidate next_word, not an executed route.',
                   'One run per policy. The approximate choice agrees on the first leg. No causal attribution to verification.',
                   'The new-path execution status can supersede the previous-plan status. See missing_previous_plan_status.',
                   'No ROS replay, RViz pixels, contact dynamics, hardware or recreated sensor data.']}


def t(ns):
    return f'{ns/1e9:.1f} s'


def end_label(v):
    return f'({v[0]:.2f}, {v[1]:.2f})   {degrees(v[2]):+.0f}°   ' + {1: '前进挡', -1: '倒挡'}[v[3]]


def plot(data, report):
    p = Page(1940, 1810)
    diff = report['first_difference_ns']
    start = report['last_common_view']['rate']['entity_xyyaw']
    ns, yaw_ns, xy_ns = (diff[k] for k in ('target','yaw','xy'))
    a, b, c = (report[k] for k in ('rate','pair','pair_next_selected'))
    s = report['same_menu']['verified_pair_next_xyyaw_gear']
    recon = report['reconstruction']
    left_plan = recon['rate_selected']
    right_plan = recon['pair_selected']
    forecast = recon['pair_predicted_only']
    p.label(66, 54, f'第 {a["decision_id"]} 次选点不同，两份计划的平移轨迹却重合', 49, INK, 'Bold')
    p.label(1870, 59, '室内仿真   /   39 s   /   CMU', 28, MUTED, 'Medium', 'rm')
    p.label(68, 118, f'前 {report["common_observations"]} 帧实体位姿和点云哈希逐帧相同。最后共同视点在 {t(ns)}，位于 ({start[0]:.2f}, {start[1]:.2f}) m，车头朝向 {degrees(start[2]):+.2f}°。', 29, MUTED)
    p.rule(68, 161, 1872)
    top, ppm = 254, 224
    w, h = round(3.60*ppm), round(3.25*ppm)
    for left, policy in [(128, 'rate'), (1080, 'pair')]:
        col = TRACK if policy == 'rate' else ACCENT
        title = 'rate    /    v62 单段计划与执行' if policy == 'rate' else 'pair    /    v62 两段前瞻与 v87 改选'
        p.label(left, 206, title, 33, col, 'Bold')
        def pt(v):
            return (round(left+v[0]*ppm), round(top+(2.65-v[1])*ppm))
        p.d.rectangle((left,top,left+w,top+h), fill='#F3F7F9', outline='#B5C6CF',width=2)
        for k in range(8):
            x,y = pt((k/2, -0.6))
            p.d.line((x,top,x,y), fill='#D6E1E7',width=2)
            p.label(x,y+24,f'{k/2:g}',22,MUTED,anchor='mm')
        for k in range(-1,6):
            x,y = pt((0,k/2))
            p.d.line((x,y,x+w,y), fill='#B9C9D2' if k==0 else '#D6E1E7',width=2)
            p.label(left-15,y,f'{k/2:g}',22,MUTED,anchor='rm')
        p.label(left-10,top-24,'y / m',22,MUTED,'Medium','rm')
        p.label(left+w-3,top+h+56,'x / m',22,MUTED,'Medium','rm')
        def trace(seg, color):
            path = data[policy]['tr'][seg['version']-1:seg['arrival_version']]
            coords = [pt(pose(r)) for r in path]
            require(all(left<=x<=left+w and top<=y<=top+h for x,y in coords), 'clipped trajectory')
            for width,fill in ((15,'white'),(9,color)):
                p.d.line(coords,fill=fill,width=width,joint='curve')
        def forecast_path(plan):
            path = [pt(decode(g)) for g in plan['grid_states']]
            # Carry dash phase over the short grid primitives, including the retrace.
            for width, color in ((13,'white'), (7,AMBER)):
                phase = 0.
                for (x,y),(u,v) in zip(path,path[1:]):
                    length = dist((x,y),(u,v))
                    offset = 0.
                    while offset < length - 1e-6:
                        on = phase < 16
                        stop = min(length, offset + (16 if on else 27)-phase)
                        if on:
                            def point(at):
                                return (round(x+(u-x)*at/length),round(y+(v-y)*at/length))
                            p.d.line((point(offset),point(stop)),fill=color,width=width)
                        phase = (phase+stop-offset) % 27
                        if abs(phase-16)<1e-6:
                            phase = 16
                        if abs(phase-27)<1e-6:
                            phase = 0
                        offset = stop
        def state(q, color, hollow=False):
            x,y = pt(q)
            tail = (x,y)
            dest = (round(x+52*cos(q[2])),round(y-52*sin(q[2])))
            p.arrow(tail, dest, 'white', 13, 25)
            p.arrow(tail, dest, color, 7, 20)
            if hollow:
                p.d.polygon([(x,y-14),(x+14,y),(x,y+14),(x-14,y)], fill='white',outline=color,width=5)
            else:
                p.dot((x,y),13,color,'white',3)
        def tag(x,y,text,color,size=25,anchor='lm'):
            p.label(*pt((x,y)),text,size,color,'Bold',anchor)
        if policy == 'rate':
            trace(a, TRACK)
            state(a['end_xyyaw_gear'], TRACK)
            tag(.19,2.35,'第 4 点   ·   '+t(a['arrival']['stamp_ns'])+' 确认到达',TRACK,28)
            tag(.19,2.12,end_label(a['end_xyyaw_gear']),TRACK)
            tag(.15,1.57,'首动作   −   顺时针',MUTED,23)
            tag(.15,1.37,t(a['first_displacement']['stamp_ns'])+' 开始倒车',MUTED,23)
            tag(.15,1.17,f'下发并执行 {left_plan["length_m"]:.3f} m',TRACK,23)
            pivot = decode(right_plan['end_grid'])
            p.dot(pt(pivot),9,'white',TRACK,4)
            tag(1.91,.52,'倒车到达同一折返点',TRACK,22)
            tag(1.91,.33,'再向前驶回 0.20 m',TRACK,22)
            p.d.line([pt((1.83,.49)),pt((1.69,.49)),pt((1.02,.22))],fill=MUTED,width=2)
        else:
            trace(b, ACCENT)
            trace(c, VIOLET)
            forecast_path(forecast)
            state(b['end_xyyaw_gear'], ACCENT)
            state(c['end_xyyaw_gear'], VIOLET)
            state(s, AMBER, True)
            tag(.12,2.42,'第 5 点   ·   '+t(c['arrival']['stamp_ns'])+' 确认到达',VIOLET,26)
            tag(.12,2.21,end_label(c['end_xyyaw_gear']),VIOLET,24)
            tag(.12,1.70,'首动作   +   逆时针',MUTED,23)
            tag(.12,1.50,t(b['first_displacement']['stamp_ns'])+' 开始前进',MUTED,23)
            tag(3.46,.92,'预测后继  +45°  前进挡',AMBER,22,'rm')
            tag(3.46,.73,f'{forecast["length_m"]:.3f} m，未下发',AMBER,22,'rm')
            tag(.12,1.30,f'下发首段 {right_plan["length_m"]:.3f} m',ACCENT,23)
            tag(1.37,.15,'第 4 点   ·   '+t(b['arrival']['stamp_ns'])+' 确认到达',ACCENT,25)
            tag(1.37,-.05,end_label(b['end_xyyaw_gear']),ACCENT,23)
        state(start, INK)
        tag(.81,-.37,'共同起点',INK,23,'rm')
    for x, col, label in [(70,TRACK,'rate 实驶'),(354,ACCENT,'pair 首段实驶'),(704,VIOLET,'pair 改选后实驶')]:
        p.d.line((x,1086,x+58,1086),fill=col,width=8)
        p.label(x+74,1086,label,25,col,'Medium')
    for x in (1100,1126,1152):
        p.d.line((x,1086,x+15,1086),fill=AMBER,width=7)
    p.label(1184,1086,'pair 当时核验的后继，未下发',25,AMBER,'Medium')
    p.label(68,1136,'同尺度世界坐标。箭头为车头朝向（从 +x 逆时针为正）。实驶末挡取到达前最后一次平移，停车时挡位未知。',25,MUTED)
    p.rule(68,1174,1872)
    p.label(69,1215,'仿真时间与回执',30,INK,'Bold')
    p.label(536,1215,'rate',30,TRACK,'Bold')
    p.label(1210,1215,'pair',30,ACCENT,'Bold')
    def row(y, label, v1, v2):
        p.label(69,y,label,26,INK,'Medium')
        p.label(536,y,v1,26,INK)
        p.label(1210,y,v2,26,INK)
    row(1268,t(ns)+'    v62 首次选点不同',end_label(a['end_xyyaw_gear']),end_label(b['end_xyyaw_gear']))
    def turn(policy):
        e = report['event_receipts'][str(yaw_ns)][policy]
        return f'转动 {e["turn_rad"]:+.2f} rad，朝向 {degrees(e["entity_xyyaw"][2]):+.2f}°'
    row(1320,t(yaw_ns)+'    朝向、扫描哈希首次不同',turn('rate'),turn('pair'))
    def xy(policy):
        e = report['event_receipts'][str(xy_ns)][policy]
        x,y = e['entity_xyyaw'][:2]
        return f'({x:.2f}, {y:.2f}) m，' + ('原地转向' if e['turn_rad'] else f'前进 {e["signed_m"]:.2f} m')
    row(1372,t(xy_ns)+'    位置首次不同',xy('rate'),xy('pair'))
    p.rule(68,1411,1872)
    p.label(68,1454,'v62 计划逐步核对',31,INK,'Bold')
    p.label(486,1454, f'两份计划均为 {left_plan["length_m"]:.3f} m，剔除原地转向后，{recon["equal_ordered_translation_endpoints"]} 个平移步逐点同位，车头均相差 180°，挡位相反。',25,INK,'Medium')
    def leg_text(plan):
        return '   →   '.join(('前进' if k=='F' else '倒车')+str(v)+' 步' for k,v in plan['runs'] if k in 'FR')
    p.label(68,1509,'rate    '+leg_text(left_plan),26,TRACK,'Medium')
    p.label(845,1509,'pair    '+leg_text(right_plan),26,ACCENT,'Medium')
    p.label(1110,1509,'→   预测 '+leg_text(forecast),26,AMBER,'Medium')
    p.label(68,1565, f'{t(ns)} 的 pair 预测后继为 {end_label(s)}，与 rate 第 4 点同位。虚线由日志中的 next_word 逐步复原。',26,AMBER,'Medium')
    p.label(68,1618, f'{t(c["stamp_ns"])} 的 v87 改选为 {end_label(c["end_xyyaw_gear"])}，与原后继相距 {report["same_menu"]["verified_next_vs_actual_next_xy_gap_m"]:.2f} m。图中三段实驶轨迹均与各自下发计划逐步吻合。',25,INK)
    p.label(68,1671,'同一候选集的反事实排序中，rate 首选与左图一致，approx 首选与右图第 4 点一致。仅凭这次分叉无法归因于后继核验。',25,INK)
    p.rule(68,1716,1872)
    p.label(68,1760,'来源   indoor_explorelongrvizrate39 / indoor_explorelongrvizpair39   ·   trajectory、audit 与 sweep   ·   仿真时间，离线绘图，非 RViz 截图',22,MUTED)
    p.save('policy_branch')


if __name__ == '__main__':
    runs = {policy: load(policy) for policy in RUNS}
    report = compare(runs)
    plot(runs, report)
    (OUT/'policy_branch.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    print(report['first_difference_ns'])
