"""Component checks on immutable historical records. Never creates a trial, HT or execution record."""
from collections import Counter, defaultdict
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path
import sqlite3
import struct
from tempfile import TemporaryDirectory
from unittest.mock import patch

if __package__:
    from . import check_receipts as audit
    from .budget import Budget
else:
    import check_receipts as audit
    from budget import Budget

SIM = Path(__file__).resolve().parent.parent
OLD = SIM/'tunnel_explorewirecmu01'
TICK = audit.TICK


def denied(call):
    try:
        call()
    except (ValueError, FileNotFoundError):
        return
    raise AssertionError('damaged or missing evidence was accepted')


def original():
    db = OLD/'observations/observations_0.db3'
    sql = """SELECT m.id,t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
             WHERE t.name IN ('/scout/path','/scout/execution_status','/scout/navigation_status')
             ORDER BY m.id"""
    with closing(sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)) as con:
        for seq,topic,raw in con.execute(sql):
            if topic == '/scout/path':
                sec,sub = struct.unpack_from('<iI',raw,4)
                t = sec*10**9 + sub
            else:
                t = json.loads(audit._string(raw))['stamp_ns']
            yield seq,topic,t,raw


def _old_paths():
    """The old wire has no source_version on feedback and no terminal. Check only actual controls."""
    track = list(map(json.loads,(OLD/'trajectory.jsonl').read_bytes().splitlines()))
    events = defaultdict(list)
    paths = {}
    reports = {}
    for _,topic,t,b in original():
        if topic == '/scout/path':
            paths[t] = b
        elif topic == '/scout/execution_status':
            events[t].append(json.loads(audit._string(b)))
        else:
            reports[t] = json.loads(audit._string(b))
    assert len(paths) == len(reports) == 61 and len(track) == 62
    counts, errors = Counter(), []
    for v,(q,nxt) in enumerate(zip(track,track[1:]),1):
        t = v*TICK
        assert nxt['source_version'] == v and nxt['nav_ack_ns'] == nxt['source_plan_ns'] == t
        route = audit._path(paths[t],t)
        assert len(route) == reports[t]['path_poses'] and reports[t]['ok']
        word = reports[t]['word']
        audit._geometry(route,word,q['odom_xyyaw'],v)
        if word:
            wrong = word[:-1] + word[-1].translate(str.maketrans('FR+-','RF-+'))
            denied(lambda: audit._geometry(route,wrong,q['odom_xyyaw'],v))
        assert events[t][1]['reason'] == 'path_received' and events[t][1]['path_stamp_ns'] == t
        index,d,a = audit._next(q['odom_xyyaw'],route,events[t][1]['waypoint'])
        assert index == events[t+TICK][0]['waypoint']
        errors.append(audit._motion(q,nxt,d,a))
        counts['forward' if d>0 else 'reverse' if d<0 else 'pivot' if a else 'stationary'] += 1
    assert counts == dict(forward=35,reverse=11,pivot=12,stationary=3)
    denied(lambda: audit._path(paths[TICK][:-1],TICK))
    denied(lambda: audit._path(paths[TICK],2*TICK))
    denied(lambda: audit._motion(track[0],track[1],0.,0.))
    denied(lambda: audit._motion(track[0],track[2],track[1]['signed_m'],0.))
    return dict(controls=len(errors),types=dict(counts),max_xy_m=max(x for x,y in errors),
                max_yaw_rad=max(y for x,y in errors))


def test_old_paths():
    _old_paths()


def _wire_order():
    """Compare successive raw payloads, never treat this extracted list as the missing publication journal."""
    wire = [x for x in original() if x[2] <= 61*TICK]
    originals = [audit._string(b) for _,topic,_,b in wire if topic == '/scout/execution_status']
    with patch.object(audit.packet_store,'iter_wire',return_value=wire):
        actual,nav,order = audit._wire(OLD,originals,61)
        assert len(originals) == 125 and len(nav) == len(actual) == 61
        assert len(actual[21*TICK]) == 3 and actual[21*TICK][-1]['state'] == 'reached'
        denied(lambda: audit._wire(OLD,originals[:-1],61))
        denied(lambda: audit._wire(OLD,originals[:1]+originals[2:],61))
        denied(lambda: audit._wire(OLD,originals[:2][::-1]+originals[2:],61))
        denied(lambda: audit._wire(OLD,originals+originals[-1:],61))
    with patch.object(audit.packet_store,'iter_wire',return_value=[wire[0],*wire]):
        denied(lambda: audit._wire(OLD,originals,61))
    return dict(raw_old_feedback=len(originals),sequence_sha256=order)


def test_wire_order():
    _wire_order()


def indoor(label):
    folder = SIM/label
    p = folder/'feedback/trajectory.jsonl'
    if not p.exists():
        p = folder/'trajectory.jsonl'
    rows = list(map(json.loads,p.read_bytes().splitlines()))
    events = defaultdict(list)
    with (folder/'audit.jsonl').open() as f:
        for row in map(json.loads,f):
            if row['topic'] == 'execution_status':
                e = row['result']
                events[e['stamp_ns']//TICK].append(e)
    return rows,events


def test_arrival_and_terminal_boundary():
    rows,events = indoor('path_ticks.AQnGQM55/pair_path_ticks')
    q = rows[20]
    follow = audit._Follower('indoor')
    # Act only on the one-position end Path. Use the measured authorized target.
    status = rows[21]['source_status']
    assert status['version'] == 21 and status['path_poses'] == 1 and status['word'] == ''
    assert follow.advance(q,[status['target']],events[21][1:]) == (0.,0.)
    assert follow.state == 'reached'
    follow.readback(rows[21],events[22],False)
    denied(lambda: follow.readback(rows[21],events[22],True))
    denied(lambda: follow.readback(rows[21],events[22][1:],True))
    assert events[21][-1]['state'] == events[22][0]['state'] == 'reached'
    assert events[21][-1]['path_stamp_ns'] == events[22][0]['path_stamp_ns'] == 21*TICK
    # Historical last readback is the previous plan only. It cannot certify closure.
    last = rows[-1]
    follow.state,follow.reason,follow.index = last['state'],last['reason'],events[390][0]['waypoint']
    follow.readback(last,events[390],True)
    denied(lambda: follow.readback(last,events[390]*2,True))


def _refusal():
    rows,events = indoor('indoor_door_probe01')
    follow = audit._Follower('indoor')
    follow.state,follow.reason,follow.index = 'tracking','path_received',1
    for v in range(939,947):
        q,nxt = rows[v-1:v+1]
        nav = nxt['source_status']
        assert nav['version'] == v and not nav['ok'] and nav['path_poses'] == 0
        follow.readback(q,events[v],False)
        d,a = follow.advance(q,[],events[v][1:])
        assert d == a == 0. and follow.state == 'stopped'
        audit._motion(q,nxt,d,a)
        denied(lambda: follow.advance(q,[],events[v][1:2]))
    return 8


def test_refusal():
    _refusal()


def test_gate_component():
    """Exercise the Budget codec only in memory with a historical prefix, never seal it as evidence."""
    raw = {t:audit._string(b) for _,topic,t,b in original() if topic == '/scout/navigation_status'}
    lines = (OLD/'trajectory.jsonl').read_bytes().splitlines(keepends=True)
    count = 22
    gate = Budget(count)
    for i,b in enumerate(lines[:count],1):
        row = json.loads(b)
        gate.authorize((i-1)*TICK,row['signed_m'],row['turn_rad'])
        gate.readback(i*TICK)
        status = json.loads(raw[i*TICK])
        gate.accept(i*TICK,row['odom_xyyaw'],status,status['path_poses'])
    with TemporaryDirectory() as tmp:
        path = Path(tmp)/'historical_prefix.jsonl'
        path.write_bytes(b''.join(lines[:count]))
        entity = [row[k] for k in ('x','y','yaw')]
        component = gate.terminal(raw[count*TICK].decode(),row['odom_xyyaw'],entity,status['path_poses'],
                                  '/scout_sim/run_0000000000000000',path)
        # Unavailable outgoing journal: exercise the binding against a distinct known test digest.
        marker = sha256(b'component test only').hexdigest()
        args = (row,count,status,raw[count*TICK],sha256(path.read_bytes()).hexdigest(),marker)
        denied(lambda: audit._terminal(component,*args))
        component['published_feedback_sha256'] = marker
        audit._terminal(component,*args)
        for key,bad in (('locked',False),('motion_issued',True),('published_steps',count+1),
                        ('frames',count+1),('intervals',count),('source_version',count-1),
                        ('source_status_raw',raw[TICK].decode()),('source_status_sha256',''),
                        ('trajectory_sha256',''),('published_feedback_sha256',''),('session',''),
                        ('odom_xyyaw',lines[0].decode()),('entity_xyyaw',[0.,0.,0.])):
            denied(lambda: audit._terminal(dict(component,**{key:bad}),*args))
    denied(lambda: audit.verify_receipts(OLD,count))


def test_safety():
    _,_,_,b = next(row for row in original() if row[1] == '/scout/navigation_status')
    nav = json.loads(audit._string(b))
    issues = defaultdict(list)
    audit._support(nav,issues)
    assert not issues
    for key in ('executed_hard_cells','executed_unsupported_cells','executed_expired_prior_cells'):
        flags = defaultdict(list)
        audit._support(dict(nav,**{key:1}),flags)
        assert flags[key.removesuffix('_cells')] == [nav['version']]


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Run without -O')
    result = dict(scope='CPU component checks on old Tunnel and Indoor records. No study run or terminal proof.',
                  tunnel=_old_paths(),wire=_wire_order(),indoor_refused=_refusal())
    test_arrival_and_terminal_boundary()
    test_gate_component()
    test_safety()
    print(json.dumps(dict(result,arrival_and_repeated_feedback=True,terminal_codec=True,
                          old_capture_denied=True,safety_separate=True),indent=2,allow_nan=False))
