"""Independent study executor audit. Read archives only, including before seal.json exists."""
from collections import Counter, defaultdict
from hashlib import sha256
import json
import math
from pathlib import Path
import re
import struct

if __package__:
    from . import packet_store
else:
    import packet_store

TICK = 100_000_000
POSE_TOL = 2.e-7
APPROVED = {'verified', 'revalidated', 'verified_prefix', 'at_goal'}


def check(ok, why):
    if not ok:
        raise ValueError(why)


def exact(a, b):
    """Compare JSON types too, e.g. an integer counter may never be a boolean."""
    return json.dumps(a, sort_keys=True, allow_nan=False) == json.dumps(b, sort_keys=True, allow_nan=False)


def near(a, b):
    return (len(a) >= 3 and len(b) >= 3 and math.dist(a[:2], b[:2]) <= POSE_TOL
            and abs(math.remainder(a[2]-b[2], math.tau)) <= POSE_TOL)


def _lines(raw):
    check(raw.endswith(b'\n') and b'\r' not in raw, 'unterminated or changed controller journal')
    return raw[:-1].split(b'\n')


def _string(b):
    n, = struct.unpack_from('<I', b, 4)
    check(b[:4] == b'\0\1\0\0' and n > 0 and 8+n <= len(b) <= ((11+n)&~3)
          and b[7+n] == 0, 'bad CDR string extent')
    return b[8:7+n]


def _path(b, t):
    """Humble little-endian Path. Alignment of the first Pose differs from later poses."""
    n, = struct.unpack_from('<I', b, 20)
    header = struct.pack('<iII4s', *divmod(t, 10**9), 4, b'map\0')
    check(b[:4] == b'\0\1\0\0' and b[4:20] == header and len(b) == (28+72*n if n else 24),
          f'bad path header or extent at {t}')
    route = []
    for i in range(n):
        off = 28+72*i if i else 24
        p = struct.unpack_from('<7d', b, 44+72*i)
        check(b[off:off+16] == header and all(map(math.isfinite, p))
              and abs(p[3])+abs(p[4]) <= 1.e-4 and abs(math.hypot(*p[5:])-1.) <= 1.e-4,
              f'bad path pose {i} at {t}')
        route.append((p[0], p[1], math.remainder(2*math.atan2(*p[5:]), math.tau)))
    return route


def _geometry(route, word, pose, version):
    """Check the issued motion word against the entire Path, including the unevaluated tail."""
    check(len(route) == len(word) + int(bool(route)), f'wrong segment count v{version}')
    if route:
        check(near(route[0], pose), f'route does not begin at measured pose v{version}')
    for i, (p, q, cmd) in enumerate(zip(route, route[1:], word)):
        angle = math.remainder(q[2]-p[2], math.tau)
        length = math.dist(p[:2], q[:2])
        if cmd in 'FR':
            signed = length if cmd == 'F' else -length
            expected = (p[0]+signed*math.cos(p[2]), p[1]+signed*math.sin(p[2]))
            valid = length > 0. and abs(angle) < 1.e-9 and math.dist(expected,q[:2]) < 1.e-9
        else:
            # Sub-nanoradian residuals can round to zero during quaternion serialization.
            valid = length < 1.e-9 and cmd in '+-' and (
                abs(angle) < 1.e-12 or (angle > 0.) == (cmd == '+'))
        check(valid, f'action {cmd} disagrees with Path v{version}, segment {i}')


def _next(pose, route, index):
    """Independent evaluation of next_motion at 0.6 m/s, 1.2 rad/s and 100 ms."""
    x,y,yaw = pose
    for i in range(index, len(route)):
        tx,ty,heading = route[i]
        distance = math.hypot(tx-x, ty-y)
        if distance > 1.e-5:
            bearing = math.atan2(ty-y, tx-x)
            backwards = math.cos(heading-bearing) < 0.
            error = math.remainder(bearing-yaw+(math.pi if backwards else 0.), math.tau)
            if abs(error) < 1.e-6:
                return i, min(distance,.06)*(-1 if backwards else 1), 0.
        else:
            error = math.remainder(heading-yaw, math.tau)
            if abs(error) < 1.e-6:
                continue
        return i, 0., max(-.12, min(.12, error))
    return len(route), 0., 0.


def _motion(q, nxt, distance, turn):
    d,a = nxt['signed_m'], nxt['turn_rad']
    check(all(type(v) in (float,int) and math.isfinite(v) for v in (d,a)) and
          abs(d) <= .0600000001 and abs(a) <= .1200000001 and not (d and a), 'invalid body command')
    check((distance == 0.) == (d == 0.) and (turn == 0.) == (a == 0.) and
          abs(distance-d) <= 1.e-12 and abs(turn-a) <= 1.e-12, 'next_motion disagrees with body command')
    x = q['x']+d*math.cos(q['yaw'])
    y = q['y']+d*math.sin(q['yaw'])
    xy = math.hypot(nxt['x']-x, nxt['y']-y)
    yaw = abs(math.remainder(nxt['yaw']-q['yaw']-a, math.tau))
    check(xy <= POSE_TOL and yaw <= POSE_TOL and abs(q['z']-nxt['z']) <= POSE_TOL,
          'entity motion disagrees with signed command')
    return xy,yaw


def _wire(root, outgoing, count):
    """Match every publication by ordinal and raw UTF-8 payload. Other topics can interleave."""
    by_stamp = defaultdict(list)
    prev = ordinal = 0
    raw_nav = {}
    order = sha256()
    for seq, topic, t, raw in packet_store.iter_wire(root):
        check(type(seq) is int and seq > prev and 0 < t <= count*TICK and t%TICK == 0, 'invalid wire order')
        prev = seq
        if topic == '/scout/navigation_status':
            check(t not in raw_nav, 'repeated navigation status')
            raw_nav[t] = _string(raw)
        if topic != '/scout/execution_status':
            continue
        payload = _string(raw)
        check(ordinal < len(outgoing) and outgoing[ordinal] == payload,
              f'execution feedback missing, changed or reordered at ordinal {ordinal+1}, wire seq {seq}')
        event = json.loads(payload)
        check(t == event['stamp_ns'] and (not by_stamp or t >= next(reversed(by_stamp))),
              'non-monotone execution stamp')
        by_stamp[t].append(event)
        ordinal += 1
        order.update(struct.pack('<QQ', ordinal, seq) + sha256(payload).digest())
    check(ordinal == len(outgoing) and len(by_stamp) == len(raw_nav) == count,
          'missing wire stamp, command or trailing execution feedback')
    return by_stamp, raw_nav, order.hexdigest()


def _event(e, q, state, reason, index, path_t, ack, scene):
    expected = dict(scene=scene, state=state, reason=reason, stamp_ns=q['stamp_ns'],
                    path_stamp_ns=path_t, waypoint=index, nav_ack_ns=ack, sync_nav=True,
                    entity_xyyaw=[q['x'],q['y'],q['yaw']])
    if path_t == ack and ack > 0:
        expected['source_version'] = ack//TICK
    check(exact(e, expected), f"execution feedback mismatch at {q['stamp_ns']} ({reason})")


class _Follower:
    def __init__(self, scene):
        self.scene = scene
        self.route, self.index = [], 0
        self.state, self.reason = 'idle', 'awaiting_path'
        self.orders = Counter()

    def readback(self, q, events, final):
        t = q['stamp_ns']
        prior = t-TICK if t > TICK else -1
        check(q['state'] == self.state and q['reason'] == self.reason and events,
              f'wrong readback state at {t}')
        _event(events[0], q, self.state, self.reason, self.index, prior, prior, self.scene)
        if final:
            check(len(events) == 1, 'terminal observation generated new execution feedback')

    def advance(self, q, route, callbacks):
        """Replay Path and ACK permutations using controller reports, never observer timing."""
        t, pose = q['stamp_ns'], q['odom_xyyaw']
        prior = t-TICK if t > TICK else -1
        if not route:
            check(len(callbacks) == 2, 'refusal must publish two stop reports')
            path_first = callbacks[0]['reason'] == 'empty_path'
            self.route, self.state = [], 'stopped'
            first, self.reason = ('empty_path','navigation_not_ready') if path_first else (
                'navigation_not_ready','empty_path')
            _event(callbacks[0],q,'stopped',first,self.index,t if path_first else prior,
                   prior if path_first else t,self.scene)
            _event(callbacks[1],q,'stopped',self.reason,self.index,t,t,self.scene)
            self.orders['path_first' if path_first else 'ack_first'] += 1
            return 0.,0.
        if self.route == route and self.state == 'tracking':
            self.orders['unchanged_route_order_unobservable'] += 1
        else:
            check(callbacks and (len(route) == 1 or math.dist(pose[:2],route[0][:2]) <= .25),
                  'missing path report or detached path')
            self.route = route
            self.index = int(len(route)>1 and math.dist(pose[:2],route[0][:2]) < 1.e-5 and
                             abs(math.remainder(pose[2]-route[0][2],math.tau)) < 1.e-5)
            self.state, self.reason = 'tracking','path_received'
            ack = callbacks[0]['nav_ack_ns']
            check(ack in (prior,t), 'wrong path callback ACK')
            _event(callbacks[0],q,self.state,self.reason,self.index,t,ack,self.scene)
            self.orders['path_first' if ack == prior else 'ack_first'] += 1
            callbacks = callbacks[1:]
        self.index,d,a = _next(pose,route,self.index)
        if self.index == len(route):
            self.route, self.state, self.reason = [], 'reached', 'all_waypoints'
            check(len(callbacks) == 1, 'missing or repeated pre-step reached')
            _event(callbacks[0],q,self.state,self.reason,self.index,t,t,self.scene)
        else:
            check(not callbacks, 'unexpected extra execution feedback')
        return d,a


def _terminal(row, last, count, status, raw, trace_hash, feedback_hash):
    t = count*TICK
    expected = dict(frames=count, intervals=count-1, published_steps=count, locked=True, motion_issued=False,
                    source_version=count, stamp_ns=t, nav_ack_ns=t, source_plan_ns=t,
                    path_poses=status['path_poses'], source_status=status, source_status_raw=raw.decode('utf8'),
                    source_status_sha256=sha256(raw).hexdigest(), trajectory_sha256=trace_hash,
                    published_feedback_sha256=feedback_hash)
    check(all(k in row and exact(row[k],v) for k,v in expected.items()), 'incorrect terminal receipt or digest')
    check(re.fullmatch('/scout_sim/run_[0-9a-f]{16}',row['session']) and
          type(row['wall_ns']) is int and row['wall_ns'] > 0, 'invalid terminal session or clock')
    check(near(row['entity_xyyaw'], [last['x'],last['y'],last['yaw']]) and
          exact(row['odom_xyyaw'], last['odom_xyyaw']) and near(row['entity_xyyaw'],row['odom_xyyaw']),
          'terminal pose mismatch')


def _support(nav, issues):
    v = nav['version']
    for prefix in ('executed','swept'):
        counts = {k: nav.get(prefix+'_'+k+'_cells') for k in
                  ('support','measured','prior','hard','unsupported','expired_prior')}
        bad = any(type(n) is not int or n < 0 for n in counts.values())
        if bad or counts['support'] != sum(counts[k] for k in ('measured','prior','unsupported')) or (
                (prefix == 'executed' or nav['ok']) and not counts['support']):
            issues[prefix+'_invalid_counts'].append(v)
        for k in ('hard','unsupported','expired_prior'):
            if counts[k]:
                issues[prefix+'_'+k].append(v)


def _verify(root, count):
    check(type(count) is int and count >= 2, 'invalid frame budget')
    folder = root/'feedback'
    trace = (folder/'trajectory.jsonl').read_bytes()
    published = (folder/'published_feedback.jsonl').read_bytes()
    terminal = (folder/'terminal.json').read_bytes()
    rows = list(map(json.loads,_lines(trace)))
    check(len(rows) == count, 'missing or excess entity readbacks')
    lines = _lines(published)
    events, nav_raw, order_hash = _wire(root,lines,count)
    scene = events[TICK][0]['scene']
    check(scene in ('indoor','tunnel') and (count != 1201 or scene == 'tunnel'), 'unexpected scene')
    follower = _Follower(scene)
    first = rows[0]
    check(first['source_status'] is None and first['source_version'] is None
          and first['source_plan_ns'] == first['nav_ack_ns'] == -1
          and first['signed_m'] == first['turn_rad'] == 0.
          and near([first['x'],first['y'],first['yaw']],(0.,0.,0.)), 'bad initial observation')
    stats, issues = Counter(), defaultdict(list)
    max_xy = max_yaw = 0.
    commands = iter(packet_store.iter_commands(root))
    for v, q in enumerate(rows,1):
        t = v*TICK
        stamp, nav, raw_path = next(commands)
        check(t == stamp == q['stamp_ns'] and type(q['stamp_ns']) is int and
              all(type(nav[k]) is int and nav[k] == t for k in ('stamp_ns','map_ns','plan_ns'))
              and type(nav['version']) is int and nav['version'] == v and
              exact(nav,json.loads(nav_raw[t])), f'wrong status or source stamp v{v}')
        pose = q['odom_xyyaw']
        check(len(pose) == 3 and near(pose,[q['x'],q['y'],q['yaw']]) and near(nav['measured_pose'],pose)
              and math.isfinite(q['z']) and type(q['points']) is int and q['points'] > 0
              and re.fullmatch('[a-f0-9]{64}',q['cloud_sha256']), f'bad entity or scan v{v}')
        route = _path(raw_path,t)
        check(type(nav['ok']) is bool and nav['ok'] == bool(route) == (nav['status'] in APPROVED)
              and nav['status'] != 'input_rejected' and type(nav['path_poses']) is int
              and nav['path_poses'] == len(route) == len(nav['word'])+int(nav['ok'])
              and re.fullmatch('[FR+-]*',nav['word']), f'permission or route mismatch v{v}')
        _geometry(route,nav['word'],pose,v)
        _support(nav, issues)
        follower.readback(q,events[t],v == count)
        if v == count:
            break
        nxt = rows[v]
        check(exact(nxt['source_status'],nav) and type(nxt['source_version']) is int
              and nxt['source_version'] == v and type(nxt['nav_ack_ns']) is int
              and type(nxt['source_plan_ns']) is int and nxt['nav_ack_ns'] == nxt['source_plan_ns'] == t,
              f'unbound command v{v}')
        d,a = follower.advance(q,route,events[t][1:])
        xy,yaw = _motion(q,nxt,d,a)
        max_xy,max_yaw = max(max_xy,xy),max(max_yaw,yaw)
        stats['approved' if nav['ok'] else 'refused'] += 1
        stats['translation' if d else 'pivot' if a else 'stationary'] += 1
        stats['reached'] += int(follower.state == 'reached')
    check(next(commands,None) is None, 'extra command beyond terminal observation')
    receipt = json.loads(terminal)
    trace_hash, feedback_hash = sha256(trace).hexdigest(),sha256(published).hexdigest()
    _terminal(receipt, rows[-1], count, nav, nav_raw[t], trace_hash, feedback_hash)
    return dict(ok=True,complete=True,session=receipt['session'],scene=scene,frames=count,intervals=count-1,
                published_steps=count,last_version=count,feedback=len(lines),feedback_order_sha256=order_hash,
                callback_orders=dict(follower.orders),approved=stats['approved'],refused=stats['refused'],
                reached=stats['reached'],translations=stats['translation'],pivots=stats['pivot'],
                stationary=stats['stationary'],terminal_ok=nav['ok'],terminal_status=nav['status'],
                terminal_motion_issued=False,trajectory_sha256=trace_hash,published_feedback_sha256=feedback_hash,
                terminal_sha256=sha256(terminal).hexdigest(),max_xy_error_m=max_xy,max_yaw_error_rad=max_yaw,
                safety_ok=not issues,safety_flags={k:dict(count=len(v),versions=v) for k,v in sorted(issues.items())})


def verify_receipts(root: Path, count: int) -> dict:
    """Check controller evidence before sealing. Physical clearance is a separate judgement."""
    try:
        return _verify(Path(root), count)
    except (KeyError, IndexError, TypeError, StopIteration, struct.error, OverflowError) as exc:
        raise ValueError(f'invalid or incomplete controller evidence: {exc}') from exc


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('count', type=int)
    args = parser.parse_args()
    print(json.dumps(verify_receipts(args.root,args.count), indent=2, allow_nan=False))
