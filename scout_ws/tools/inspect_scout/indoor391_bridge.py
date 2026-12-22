"""Read-only audit of the Indoor TARE five-scan adapter and Scout controller.

From scout_ws run python3 -B tools/inspect_scout/indoor391_bridge.py
Only the report is written. No ROS, model inference, planning or simulation.
"""
from collections import Counter, defaultdict
from hashlib import sha256
import json
from math import atan2, copysign, cos, dist, fsum, hypot, pi, remainder, sin, tau
from pathlib import Path
from struct import unpack_from
from zipfile import ZipFile

WS = Path(__file__).resolve().parents[2]
RUN = Path('/mnt/data/scout_research_20261219/sim77/tare39_01')
BRIDGE = RUN/'bridge/evidence/tare/tare39_01'
FB = RUN/'feedback'
REF = WS/'evidence/exploration/tunnel120'
OUT = WS/'evidence/visual/indoor391_bridge.json'
TICK = 100_000_000
N = 391
EPS = 1e-9


def check(test, message):
    if not test:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    return [json.loads(l) for l in path.read_bytes().splitlines()]


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def close(a, b):
    return dist(a, b) < EPS


def wrap(x):
    return remainder(x, tau)


def wire_path(blob, stamp):
    """Decode planar nav_msgs/Path and check every nested header (XCDR1 LE)."""
    p = 4
    def header():
        nonlocal p
        sec, ns, length = unpack_from('<iII', blob, p)
        check(sec*10**9 + ns == stamp and ns < 10**9 and length == 4 and
              blob[p+12:p+16] == b'map\0', 'Path stamp/frame')
        p += 16
    header()
    count, = unpack_from('<I', blob, p)
    p += 4
    check(count <= len(blob)//64, 'invalid Path length')
    points = []
    for _ in range(count):
        header()
        p += (4-p) % 8
        x, y, _z, a, b, c, d = unpack_from('<7d', blob, p)
        check(abs(a)+abs(b)+abs(hypot(c,d)-1) < EPS, 'nonplanar Path')
        points.append([x, y, wrap(2*atan2(c,d))])
        p += 56
    check(p == len(blob), 'Path tail')
    return points


def read_wire():
    index = read(RUN/'wire.json')
    wire, events = defaultdict(dict), []
    check(index['complete'] and index['continuous_pairs'] == N, 'wire not complete')
    with ZipFile(RUN/'wire.zip') as z:
        names = set()
        for item in index['messages']:
            name = item['name']
            blob = z.read(name)
            stamp = item['stamp_ns']
            topic = item['topic'].split('/')[-1]
            check(name not in names and len(blob) == item['bytes'] and
                  blob[:4] == b'\0\1\0\0' and sha256(blob).hexdigest() == item['sha256'], name)
            names.add(name)
            if topic == 'path':
                msg = wire_path(blob, stamp)
            else:
                size, = unpack_from('<I', blob, 4)
                check(0 < size <= len(blob)-8 and blob[7+size] == 0 and len(blob)-8-size <= 3,
                      'CDR string '+name)
                msg = json.loads(blob[8:7+size])
                check(msg['stamp_ns'] == stamp, 'wire stamp')
            if topic == 'execution_status':
                events.append(msg)
            else:
                check(stamp not in wire[topic], 'duplicate wire message')
                wire[topic][stamp] = msg
        check(len(names) == len(z.namelist()) and set(z.namelist()) == names, 'wire file index')
    stamps = [v*TICK for v in range(1,N+1)]
    check(set(wire) == {'path','navigation_status','actions'} and
          all(sorted(series) == stamps for series in wire.values()), 'command coverage')
    check(events == rows(FB/'published_feedback.jsonl'), 'unmatched wire execution')
    return wire, events


def leading(pose, path):
    """Geometric leading steps only. For an old plan use its last waypoint cursor.
    Stops at the first nonzero translation. No map or future permission is assumed.
    """
    x, y, yaw = pose
    turns = []
    for index, (tx,ty,target) in enumerate(path[1:], 1):
        gap = hypot(tx-x,ty-y)
        if gap > 1e-5:
            direction = atan2(ty-y,tx-x)
            reverse = cos(target-direction) < 0
            angle = wrap(direction-yaw+(pi if reverse else 0.))
        else:
            angle = wrap(target-yaw)
        while abs(angle) >= 1e-6:
            delta = copysign(min(.12,abs(angle)),angle)
            turns.append(delta)
            yaw = wrap(yaw+delta)
            angle -= delta
        if gap > 1e-5:
            step = (-1 if reverse else 1)*min(.06,gap)
            return dict(turns_rad=turns, first_move_step=len(turns)+1,
                        first_move_m=step, first_move_heading_rad=direction, vertex=index,
                        first=[0.,turns[0]] if turns else [step,0.])
    check(not path, 'no translation on a nonempty Path')
    return dict(turns_rad=[], first_move_step=None, first=[0.,0.])


def nearest_edge(origin, path):
    candidates = []
    for j,(a,b) in enumerate(zip(path,path[1:])):
        dx,dy = b[0]-a[0], b[1]-a[1]
        if dx*dx+dy*dy < 1e-20:
            continue
        u = max(0., min(1., ((origin[0]-a[0])*dx+(origin[1]-a[1])*dy)/(dx*dx+dy*dy)))
        xy = [a[0]+u*dx,a[1]+u*dy]
        candidates.append((dist(origin[:2],xy),j,u,atan2(dy,dx)))
    best = min(v[0] for v in candidates)
    return [dict(edge=[j,j+1],distance_m=d,fraction=u,heading_rad=h)
            for d,j,u,h in candidates if d-best < EPS]


def audit():
    check(read(RUN/'result.json')['terminal_verified'], 'not sealed')
    signed = read(RUN/'native_check.json')
    hashes = {}
    for filename, recorded in signed['sha256'].items():
        p = Path(filename)
        check(p.is_relative_to(RUN) and digest(p) == recorded, 'input changed '+str(p))
        hashes[str(p.relative_to(RUN))] = recorded
    seal, closed = read(FB/'seal.json'), read(FB/'closed.json')
    for filename in ('wire.json','wire.zip'):
        hashes[filename] = digest(RUN/filename)
        check(hashes[filename] == seal['files'][filename], 'wire binding')
    check(seal['complete'] and closed['locked'] and closed['seal_sha256'] == digest(FB/'seal.json')
          and seal['journal_sha256'] == digest(BRIDGE/'receipts.jsonl') and
          seal['trajectory_sha256'] == digest(FB/'trajectory.jsonl') and
          seal['feedback_sha256'] == digest(FB/'published_feedback.jsonl') and
          seal['terminal_sha256'] == digest(FB/'terminal.json'), 'closure')
    cmd, events = read_wire()
    traj = rows(FB/'trajectory.jsonl')
    decisions = rows(BRIDGE/'decisions.jsonl')
    receipts = rows(BRIDGE/'receipts.jsonl')
    joins = [r for r in receipts if r['kind']=='join']
    issued = [r for r in receipts if r['kind']=='issued']
    check(len(traj)==len(decisions)==len(joins)==len(issued)==N and
          [r['event'] for r in receipts if r['kind']=='execution'] == events, 'receipt count/order')
    native = rows(BRIDGE/'native.jsonl')
    selected = {}
    for kind in ('input','way_point','local_path','global_path','exploration_finish'):
        found = [event for event in native if event['event'] == kind]
        check([event['index'] for event in found] ==
              list(range(1,N+1) if kind=='input' else range(5,N+1,5)), 'native '+kind)
        selected[kind] = {event['index']:event for event in found}
    check(sum(k['event']=='startup_excluded' for k in native)==1, 'startup output')
    term, end = read(FB/'terminal.json'), read(BRIDGE/'terminal.json')
    check(term['locked'] and not term['motion_issued'] and term['frames']==N and term['intervals']==N-1
          and end['decision_issued'] and end['readback']==joins[-1]['consumed_readback'] and
          end['index']==N and end['stamp_ns']==term['stamp_ns']==N*TICK, 'terminal issue and stop')
    process = read(BRIDGE/'exit.json')
    check(process == signed['exit'] and process['all_reaped'] and not process['forced'] and
          {r['name']:r['pid'] for r in native if r['event']=='started'}==process['pids'], 'process exit')
    log_findings = {}
    for app in process['codes']:
        p = BRIDGE/(app+'.log')
        log = p.read_text()
        hashes[str(p.relative_to(RUN))] = digest(p)
        log_findings[app] = dict(signal_handler='signal_handler(SIGINT/SIGTERM)' in log,
                                 rcl_error='rclcpp::exceptions::RCLError' in log,
                                 guard_condition_context_invalid='failed to create guard condition: the given context is not valid' in log)
    frames = []
    boundaries = []
    for i, (entry,obs,join,issue) in enumerate(zip(decisions,traj,joins,issued,strict=True)):
        v, stamp = i+1, (i+1)*TICK
        where = ' v'+str(v)
        source = selected['input'][v]
        adapter = entry['tare']
        nav = entry['navigation']
        path = entry['path']
        action = cmd['actions'][stamp]
        pose = [obs['x'],obs['y'],obs['yaw']]
        last_obs = traj[max(i-1,0)]
        previous = [last_obs[k] for k in ('x','y','z','yaw')]
        check(obs['stamp_ns']==entry['stamp_ns']==adapter['stamp_ns']==source['stamp_ns']==join['stamp_ns']
              ==nav['plan_ns']==nav['map_ns']==issue['stamp_ns']==stamp and
              entry['index']==adapter['index']==nav['version']==issue['version']==v and
              obs['cloud_sha256']==source['cloud_sha256']==entry['cloud_sha256']==adapter['cloud_sha256']
              and join['cdr_sha256']==entry['cdr_sha256'] and join['prior_feedback']==adapter['previous_feedback']
              and nav['tare']==adapter and not adapter['reset'], 'batch binding'+where)
        check(close(pose,obs['odom_xyyaw']) and close(pose,nav['measured_pose'][:3]) and
              close([obs[k] for k in ('x','y','z','yaw')],source['end_xyzyaw']) and
              close(previous,source['start_xyzyaw']) and
              close(source['axis_xyz'][:2],[previous[0]+.1725*cos(previous[3]),previous[1]+.1725*sin(previous[3])]),
              'scan start and end'+where)
        check(cmd['navigation_status'][stamp]==nav and action=={k:nav[k] for k in ('stamp_ns','plan_ns','version','ok','word')}
              and issue['word']==nav['word'] and issue['ok']==nav['ok'] and
              len(cmd['path'][stamp])==len(path)==nav['path_poses'] and
              all(close(a,b) for a,b in zip(cmd['path'][stamp],path)), 'wire agreement'+where)
        check(abs(nav['measured_m2']-nav['measured_cells']*.04**2)<EPS, 'area'+where)
        batch = v//5*5 or None
        state = 'await_first' if batch is None else ('new' if v==batch else 'held')
        check(adapter['state']==state and adapter['source_frame']==batch==issue['source_frame']
              and nav['status']=={'await_first':'waiting_goal','new':'verified_prefix','held':'revalidated'}[state],
              'adapter state'+where)
        if batch:
            point = selected['way_point'][batch]
            axis = selected['input'][batch]['axis_xyz']
            sensor = point['xyz']
            bearing = atan2(sensor[1]-axis[1],sensor[0]-axis[0])
            calculated = [sensor[0]-.1725*cos(bearing),sensor[1]-.1725*sin(bearing),bearing]
            check(point['frame']=='map' and sensor==adapter['sensor_xyz'] and
                  close(calculated,adapter['goal']) and adapter['goal']==nav['target']==nav['requested_goal']
                  and nav['ok'] and close(path[0],pose) and path[-1]==nav['planned_end']==nav['intermediate_target']
                  and nav['intermediate'] and not nav['at_final_goal'] and adapter['valid_through']==batch+4,
                  'goal/endpoint'+where)
        else:
            check(not nav['ok'] and not path and adapter['sensor_xyz'] is None, 'wait'+where)
            axis = None
        plan = leading(pose, path)
        record = dict(v=v,stamp_ns=stamp,t_s=i/10,pose=pose,measured_cells=nav['measured_cells'],
                      measured_m2=nav['measured_m2'],sensor_xyz=adapter['sensor_xyz'],batch_axis_xyz=axis,
                      goal=adapter['goal'],lattice=nav.get('lattice_goal'),prefix=nav.get('planned_end'),
                      prefix_source=nav.get('prefix_source'),terminal_reason=nav.get('terminal_reason'),
                      path=path,batch=batch,state=state,status=nav['status'],ok=nav['ok'],word=action['word'],
                      first_move_step=plan['first_move_step'],leading_turns_rad=plan['turns_rad'],
                      first_move_heading_rad=plan.get('first_move_heading_rad'),
                      command=None,motion=None,delta_m=None,turn_rad=None,next_pose=None,new_cells=None,
                      next_readback_state=None,waypoint=None)
        if v<N:
            nxt = traj[i+1]
            readback = joins[i+1]['consumed_readback']
            after = [nxt['x'],nxt['y'],nxt['yaw']]
            ds, dw = nxt['signed_m'],nxt['turn_rad']
            expected = [pose[0]+ds*cos(pose[2]),pose[1]+ds*sin(pose[2]),wrap(pose[2]+dw)]
            check(nxt['source_version']==readback['source_version']==v and
                  nxt['source_plan_ns']==nxt['nav_ack_ns']==readback['path_stamp_ns']==readback['nav_ack_ns']==stamp
                  and nxt['source_status']==nav and nxt['stamp_ns']==readback['stamp_ns']==stamp+TICK
                  and readback['sync_nav'] and readback['waypoint']==int(nav['ok']) and
                  readback['state']==nxt['state'] and close(after,readback['entity_xyyaw']) and
                  close(after,expected) and close(plan['first'],[ds,dw]) and not (ds and dw),
                  'controller and next entity'+where)
            motion = 'translate' if ds else 'turn' if dw else 'wait'
            sym = ('F' if ds>0 else 'R') if ds else ('+' if dw>0 else '-') if dw else ''
            check(sym==action['word'][:1], 'action symbol'+where)
            increment = decisions[i+1]['navigation']['measured_cells']-nav['measured_cells']
            check(increment>=0, 'measured cells decreased'+where)
            record.update(command=[ds,dw],motion=motion,delta_m=ds,turn_rad=dw,next_pose=after,
                          new_cells=increment,next_readback_state=readback['state'],waypoint=readback['waypoint'])
        else:
            check(term['source_status']==nav and term['nav_ack_ns']==stamp, 'terminal ack')
        if batch==v and v>5:
            old = leading(pose,frames[-1]['path'])
            boundaries.append(dict(v=v,old_prefix=frames[-1]['prefix'],new_prefix=record['prefix'],
                                   old=old,new=plan,different_first=not close(old['first'],plan['first'])))
        frames.append(record)
    steps = frames[:-1]
    stalls = max(r['v'] for r in steps if r['delta_m'])+1
    last_growth = max(r['v'] for r in steps if r['new_cells'])+1
    late = steps[stalls-1:]
    turns = [r['turn_rad'] for r in late]
    changes = [b['v'] for a,b in zip(late,late[1:]) if a['turn_rad']*b['turn_rad']<0]
    updates = [r for r in late if r['state']=='new']
    check(all(r['ok'] and r['motion']=='turn' and r['next_readback_state']=='tracking' and
              r['pose'][:2]==frames[-1]['pose'][:2] for r in late), 'terminal motion')
    check(all(r['prefix_source']=='measured_hub' and r['terminal_reason'][0]=='unknown' for r in updates),
          'late prefix source')
    for r in updates:
        served = steps[r['v']-1:r['v']+4]
        check(all(b['batch']==r['v'] and b['prefix']==r['prefix'] for b in served) and
              close([b['turn_rad'] for b in served],r['leading_turns_rad'][:len(served)]),
              'leading turns before reselection')
        r['served_steps'] = len(served)
    stable = {}
    for kind in ('local_path','global_path'):
        paths = [selected[kind][r['v']] for r in updates]
        check(all(p['frame']=='map' and p['xyz']==paths[0]['xyz'] for p in paths), 'ordered native geometry')
        stable[kind] = paths[0]['xyz']
    for r in updates:
        r['nearest_local'] = nearest_edge(r['batch_axis_xyz'],stable['local_path'])
    repeating = updates[1:]
    separation = {}
    for key in ('sensor_xyz','goal','lattice','prefix'):
        vals = [r[key] for r in repeating]
        check(all(val==vals[i%2] for i,val in enumerate(vals)), 'two-state '+key)
        separation[key] = dist(vals[0][:2],vals[1][:2])
    motion = Counter(r['motion'] for r in steps)
    summary = dict(observations=len(frames),intervals=len(steps),seconds=frames[-1]['t_s'],
                   groups=len(selected['way_point']),remaining_scans=N%5,
                   states=Counter(r['state'] for r in frames),status=Counter(r['status'] for r in frames),
                   executed_status=Counter(r['status'] for r in steps),motion=motion,
                   first_move_v=next(r['v'] for r in steps if r['motion']=='translate'),
                   first_turn_v=next(r['v'] for r in steps if r['motion']=='turn'),
                   driven_m=fsum(abs(r['delta_m']) for r in steps),reverse_m=fsum(-r['delta_m'] for r in steps if r['delta_m']<0),
                   total_absolute_turn_rad=fsum(abs(r['turn_rad']) for r in steps),
                   first_measured_m2=frames[0]['measured_m2'],last_measured_m2=frames[-1]['measured_m2'],
                   last_growth_v=last_growth,last_growth_t_s=(last_growth-1)/10,
                   no_growth_s=(N-last_growth)/10,stationary_xy_start_v=stalls,
                   stationary_xy_start_t_s=(stalls-1)/10,stationary_xy=late[0]['pose'][:2],
                   stationary_xy_intervals=len(late),stationary_xy_s=len(late)/10,
                   late_new_cells=sum(r['new_cells'] for r in late),late_groups=len(updates),
                   late_positive=sum(t>0 for t in turns),late_negative=sum(t<0 for t in turns),
                   late_reversals=len(changes),late_reversal_versions=changes,
                   late_absolute_turn_rad=fsum(map(abs,turns)),late_net_turn_rad=fsum(turns),
                   late_first_move_step=Counter(str(r['first_move_step']) for r in updates),
                   late_served_steps=Counter(str(r['served_steps']) for r in updates),
                   late_geo_first_command_changed=sum(b['different_first'] for b in boundaries if b['v']>=stalls),
                   after_first_update_xy_separation_m=separation,terminal_issued=end['decision_issued'],
                   terminal_executed=term['motion_issued'],native_exit=process,exit_log=log_findings)
    # Auxiliary reports are consulted only after the raw data have been reduced.
    refs = {name:REF/f'indoor391_{name}.json' for name in ('residual','tangents','waits')}
    residual,tangents,waits = (read(refs[k]) for k in ('residual','tangents','waits'))
    check(residual['binding']['decisions_sha256']==digest(BRIDGE/'decisions.jsonl') and
          residual['binding']['closure']['seal_sha256']==closed['seal_sha256'] and
          tangents['sha256']['native']==digest(BRIDGE/'native.jsonl') and
          waits['closure']['trajectory_sha256']==digest(FB/'trajectory.jsonl'), 'reference binding')
    for b, ref in zip(boundaries,residual['boundaries'],strict=True):
        check(b['v']==ref['version'] and b['different_first']==ref['different_first'] and
              b['old_prefix']==ref['old']['endpoint'] and b['new_prefix']==ref['selected_end'],
              'handover '+str(b['v']))
        for key, ref_key in (('old','old'),('new','selected')):
            check(b[key]['first_move_step']==ref[ref_key]['tick_to_translation'] and
                  close(b[key]['first'],ref[ref_key]['first']), 'geometric timing '+str(b['v']))
        b['reference_old_same_map_valid'] = ref['old']['residual_valid']
        b['reference_old_substeps_pass'] = ref['old']['every_substep_passes']
    check(summary['first_move_v']==waits['summary']['first_translation'] and
          summary['last_measured_m2']==waits['summary']['last_measured_m2'] and
          summary['late_reversals']==tangents['sign_changes'] and
          abs(summary['late_absolute_turn_rad']-tangents['abs_turn_rad'])<EPS and
          len(late)==tangents['intervals'], 'independent reference mismatch')
    return dict(root=str(RUN),scope='Indoor 闭环仿真。原版 TARE 每五扫输出传感器路点，由 Scout 规划与控制。不能归因于原版控制器或单一模块。',
                units='map 坐标为 m，航向和转角为 rad。v1 取任务 0 s。command 是 v 至 v+1 的 [有符号平移 m, 转角 rad]，由实体记录和 Path 首动作交叉核对。v391 已签收，未执行。',
                timing='first_move_step 从 1 起计，仅按该 Path 前导转角逐段以 0.12 rad/步展开，最大 0.06 m/步。旧路径以当前实姿及上一版 Cursor 1 继续解析，仅是几何计时。',
                limits='实测格取导航签收的历史并集计数。本脚本未重算 HT。reference_old_* 仅引自同图离线残段核验，无未来授权或实走含义。',
                wire_counts={k:len(v) for k,v in cmd.items()}|{'execution_status':len(events)},
                sha256=hashes,reference_sha256={k:digest(p) for k,p in refs.items()},
                summary=summary,late_native_xyz=stable,boundaries=boundaries,frames=frames)


if __name__ == '__main__':
    result = audit()
    OUT.write_text(json.dumps(result,ensure_ascii=False,separators=(',',':'),allow_nan=False)+'\n')
    print(json.dumps(result['summary'],ensure_ascii=False,indent=2))
