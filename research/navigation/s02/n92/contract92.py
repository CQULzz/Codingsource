"""BQ D. Geometry and packet evidence only. No map creation or dispatch."""
from hashlib import sha256
from math import cos, sin
from ..n84.motion import (T, TICK, need, geometry, advance, hits, next_state, time_ns, name)
from ..n84.access import centre, wire, sha
from ..n85.masks import actual
from ..n85.proof import metric
from ..n85.network import state
from ..n84.chain import packet_digest
from ..n89.suffix89 import profile, pose


def _hash(value):
    return sha256(repr(value).encode('utf-8')).hexdigest()


def requirements(token, route_id, readers):
    need(sha(token) and type(route_id) is str and route_id.strip(), 'identity')
    uses, ordered = [], {}
    for seg, i, keys in readers:
        need(type(seg) is int and seg >= -1 and type(i) is int and i >= 0, 'indices')
        for key in keys:
            key = tuple(key)
            need(len(key) == 4, 'absolute front reader')
            xy = centre(key)  # also validates bin and threshold
            uses.append((seg, i, key, xy))
            ordered[key] = None
    return dict(token=token, route_id=route_id, keys=tuple(ordered),
                windows=tuple(dict.fromkeys(q[:2] for q in ordered)), uses=tuple(uses))


def _chart(entry, lead, words):
    expected, segments = {}, []
    u = state(entry)
    n = len(lead)
    if n:
        segments.append((-1, 0, n, None, u, 'entry'))
    for j, word in enumerate(words):
        a, lo = u, n
        need(word and type(word) is str, 'empty macro')
        for c in word:
            need(c in T.CMDS, 'command')
            expected[n] = j, u, c
            n += 1
            u = next_state(u, c)
        segments.append((j, lo, n, a, u, word))
    return expected, tuple(segments), u


def trace(token, route_id, level, root, control, *, entry=None, lead=(), words=()):
    """Score-blind T78 material. Caller binds the ordered list BEFORE any scoring.
    Control-only routes have one segment. Chart routes also use the N85 template.
    """
    root = pose(root)
    need(level in ('paid', 'strict') and len(control) <= 128, 'level or length')
    control = tuple(tuple(c) for c in control)
    need(all(len(c) == 2 and abs(c[0]) <= 16 for c in control)
         and sum(map(time_ns, control)) <= 128*TICK, 'bounded literal')
    if entry is not None:
        entry = state(entry)
        lead, words = tuple(tuple(a) for a in lead), tuple(words)
        expected, segments, final = _chart(entry, lead, words)
        need(len(control) == len(lead)+len(expected) and control[:len(lead)] == tuple(lead),
             'lead or word length')
    else:
        need(not lead and not words, 'unbound chart')
        expected, final = {}, None
        segments = ((0, 0, len(control), None, None, 'literal'),) if control else ()
    body, uses, checks, prim = {}, [], [], []
    starts, elapsed, p = [], 0, root
    def add(kind, j, i, p, action, grid=None, until=None):
        foot, ks = geometry((0., 0.), p, action)
        if grid is not None:
            u, c = grid
            need(hits(p, metric(u)), 'chart drift')
            b, k = actual(u, c)
            foot.update(b)
            ks.update(k)
        footprint = tuple(body.setdefault(xy, xy) for xy in sorted(foot))
        ks = tuple(sorted(ks))
        uses.append((j, i, ks))
        checks.append((kind, j, i, until, footprint, ks))
    add('root_stop', -1, 0, root, (0., 0.))
    if entry is not None and not lead:
        add('entry_stop', -1, 0, root, (0., 0.), (entry, 'S'))
    for i, a in enumerate(control):
        need(len(a) == 2 and abs(a[0]) <= 16, 'command range')
        dt = time_ns(a)
        j, u, c = expected.get(i, (-1 if entry is not None else 0, None, None))
        if u is not None:
            need(a == T.signed(u[2], c), 'wrong signed control')
        starts.append((elapsed, p, j))
        add('atom', j, i, p, a, (u, c) if u is not None else None)
        q = advance(p, a)
        v = next_state(u, c) if u is not None else (entry if i+1 == len(lead) else None)
        add('atom_stop', j, i, q, (0., 0.), (v, 'S') if v is not None else None)
        prim.append(dict(cmd=name(a), ds_m=a[0], dyaw_rad=a[1], dt_ns=dt,
                         start=p, end=q, start_ns=elapsed, end_ns=elapsed+dt, segment=j))
        elapsed += dt
        p = q
    if final is not None:
        need(hits(p, metric(final)), 'end state')
    blocks = wire.pack(prim, tail_ns=(-elapsed) % TICK) if prim else ()
    packets, i, actual_pose, raw_pose = [], 0, root, root
    for k, raw in enumerate(blocks):
        eff, at, before, raw_start = wire.wire_parts(raw), actual_pose, 0, raw_pose
        for req, act in zip(raw, eff):
            while i+1 < len(prim) and prim[i]['end_ns'] <= k*TICK+before:
                i += 1
            j = starts[i][2]
            until = k*TICK+req[0]
            add('request', j, i, actual_pose, req[1:], until=until)
            add('effective', j, i, actual_pose, act[1:], until=until)
            if raw_pose != actual_pose:
                add('unwrapped_request', j, i, raw_pose, req[1:], until=until)
                add('unwrapped_effective', j, i, raw_pose, act[1:], until=until)
            x, y, a, gear = raw_pose
            _, ds, da = act
            raw_pose = (x+ds*cos(a), y+ds*sin(a), a+da,
                        1 if ds>0 else -1 if ds<0 else gear)
            actual_pose = advance(actual_pose, act[1:])
            add('wire_stop', j, i, actual_pose, (0., 0.), until=until)
            need(hits(actual_pose, raw_pose), 'wrapped/unwrapped wire disagreement')
            if raw_pose != actual_pose:
                add('unwrapped_stop', j, i, raw_pose, (0., 0.), until=until)
            before = req[0]
        packets.append(dict(parts=raw, effective=eff, start=raw_start, cut=raw_pose,
                            nav_start=at, nav_cut=actual_pose,
                            end_ns=(k+1)*TICK, pad_ns=(-elapsed)%TICK if k+1==len(blocks) else 0))
    need(hits(actual_pose, p), 'wire drift')
    demand = requirements(token, route_id, uses)
    return dict(token=token, route_id=route_id, level=level, root=root, end=p,
                chart=dict(entry=entry, lead=tuple(lead), words=tuple(words)),
                end_state=final,
                controls=control, segments=segments, primitives=tuple(prim), cost_ns=elapsed,
                paid_ns=len(blocks)*TICK, packets=tuple(packets), demand=demand,
                t78=(route_id, level, tuple(sorted(body)), demand['keys']),
                checks=tuple(checks), issued=False, authorized=False)


def assess(t, source, read):
    """Callbacks must refer to the same checked page. No implied admission."""
    level, cells, gates, failures, prior = t['level'], {}, {}, [], set()
    for index, (kind, j, i, until, body, keys) in enumerate(t['checks']):
        bad = []
        for xy in (*body, *(k[:2] for k in keys), *(centre(k) for k in keys)):
            if xy not in cells:
                cells[xy] = source(xy)
            tag = cells[xy]
            if tag == 'prior_only':
                prior.add(xy)
            if tag != 'direct' and not (level == 'paid' and tag == 'prior_only'):
                bad.append((xy, tag))
        for key in keys:
            if key not in gates:
                gates[key] = read(key)[0]
            tag = gates[key]
            if tag == 'prior_direction':
                prior.add(key)
            if tag != 'input_pass' and not (level == 'paid' and tag == 'prior_direction'):
                bad.append((key, tag))
        if bad:
            failures.append((index, kind, j, i, until, tuple(dict.fromkeys(bad))))
    # Only the irreducible prefix and its real cuts qualify for first-stop evidence.
    # A nominal atom crossing T may fail beyond T. Never treat a failed full word as an offer.
    first_bad = [f for f in failures if _first_check(f[1],f[4])]
    first = None
    if t['packets']:
        first = dict(t['packets'][0], stop_verified=not first_bad,
                     failed_checks=tuple(f[0] for f in first_bad), paid_ns=TICK,
                     wire=wire.digest(t['packets'][0]['parts']), issued=False, authorized=False)
    return dict(first=first, failures=tuple(failures), prior=tuple(sorted(prior)),
                keys=tuple(gates.items()), cells=tuple(cells.items()), passed=not failures)


def relation(a, b):
    if a['status'] != 'verified' or b['status'] != 'verified':
        return dict(comparable=False, status=(a['status'], b['status']))
    need(a['token']==b['token'] and a['trace']['root']==b['trace']['root']
         and a['trace']['level']==b['trace']['level'], 'mixed price domains')
    p, q = a['first'], b['first']
    return dict(comparable=True, delta_ns=a['cost_ns']-b['cost_ns'],
                same_paid=a['paid_ns']==b['paid_ns'], same_end=hits(a['end'],b['end']),
                same_word=a['controls']==b['controls'],
                same_parts=None if not p or not q else p['parts']==q['parts'],
                same_effective=None if not p or not q else p['effective']==q['effective'],
                same_rate=None if not p or not q else profile(p['effective'])==profile(q['effective']),
                all_ties_identified=False)


def _first_check(kind,until):
    return kind in ('root_stop','entry_stop') or (until is not None and until<=TICK)


def freeze78(material_token, root, proposals, *, cut_ids=None):
    """Hand T78 a score-blind, ordered proposal set. No published page is accepted.
    Each proposal = (stable_id, level, literal_controls, chart_kwargs).
    """
    need(sha(material_token), 'material token')
    root = pose(root)
    routes, ids, order, cells, identities = [], set(), {}, set(), []
    pending = dict(cut_ids or {})
    for rid, level, controls, chart in proposals:
        need(type(rid) is str and rid.strip() and rid not in ids, 'duplicate material route')
        ids.add(rid)
        t = trace(material_token, rid, level, root, controls, **chart)
        identities.append((rid,level,t['controls'],t['chart']))
        routes.append(t['t78'])
        cells.update(t['t78'][2])
        for k in t['demand']['keys']:
            cells.update((k[:2], centre(k)))
            order[k] = None
        if rid in pending:
            cid = pending.pop(rid)
            need(type(cid) is str and cid.strip() and cid not in ids and len(t['packets'])>1,
                 'invalid or redundant stop-service id')
            ids.add(cid)
            stop_body, stop_keys = set(), {}
            for kind,_,_,until,foot,keys in t['checks']:
                if _first_check(kind,until):
                    stop_body.update(foot)
                    stop_keys.update(dict.fromkeys(keys))
            routes.append((cid,level,tuple(sorted(stop_body)),tuple(stop_keys)))
            identities.append((cid,'packet_stop',rid,t['packets'][0]['parts']))
    need(not pending,'orphan cut')
    return dict(material_token=material_token, root=root, routes=tuple(routes),
                identities=tuple(identities),
                cells=tuple(sorted(cells)), keys=tuple(order),
                windows=tuple(dict.fromkeys(k[:2] for k in order)),
                fingerprint=_hash((material_token, root, tuple(routes), tuple(identities))),
                authorization=False)


def for_i98(row, *, kind):
    """Fields for the independent registrar, never a registration itself."""
    need(kind in ('full','packet_stop') and row['status']=='verified'
         and row['first'] and row['first']['stop_verified'], 'no verified motion')
    t, first = row['trace'], row['first']
    need(t['route_id']==row['route_id']==first['route_id']
         and t['token']==row['token']==first['token']
         and row['controls']==t['controls'] and row['cost_ns']==t['cost_ns']
         and t['paid_ns']==row['paid_ns'] and first['start']==t['root']
         and first['parts']==t['packets'][0]['parts']
         and first['effective']==wire.wire_parts(first['parts'])==t['packets'][0]['effective']
         and first['cut']==t['packets'][0]['cut']
         and first['nav_cut']==t['packets'][0]['nav_cut']
         and first['wire']==wire.digest(first['parts'])
         and first['end_ns']==first['start_ns']+TICK, 'first packet binding')
    if kind=='packet_stop':
        need(t['paid_ns']>TICK, 'redundant stop')
    count = len(t['packets']) if kind=='full' else 1
    return dict(token=row['token'], route_id=row['route_id'], kind=kind, first=dict(first),
                controls=t['controls'], segments=t['segments'], primitives=t['primitives'],
                chart=t['chart'], level=t['level'], packets=t['packets'][:count],
                nominal_ns=t['cost_ns'], whole_ns=t['paid_ns'], offer_ns=count*TICK,
                start=t['root'], goal=t['packets'][count-1]['cut'], cut=first['cut'],
                parts=first['parts'], effective=first['effective'],
                effective_route=tuple(p['effective'] for p in t['packets'][:count]),
                command_sha256=first['command_sha256'], static_stop_verified=True,
                registration=None, registered=False, issued=False, authorized=False)


def verify_view(view, *, token, route_id, root, stream, run_id, i, level, controls, chart):
    """Re-derive literal geometry against a separately retained plan, no registration.
    Return the entire dependency request, not a permission or assumed page.
    """
    need(type(i) is int and i in (0,1) and type(run_id) is str and run_id.strip()
         and view['kind'] in ('full','packet_stop'), 'decision page')
    t = trace(token, route_id, level, root, controls, **chart)
    need(bool(t['packets']), 'empty word')
    n = 1 if view['kind']=='packet_stop' else len(t['packets'])
    need(view['kind']=='full' or len(t['packets'])>1, 'redundant stop')
    p = t['packets'][0]
    digest = packet_digest(stream,run_id,i+1,p['parts'])
    exp = dict(token=token, route_id=route_id, start=t['root'], level=level,
               controls=t['controls'], chart=t['chart'], segments=t['segments'],
               primitives=t['primitives'], packets=t['packets'][:n], parts=p['parts'],
               effective=p['effective'], nominal_ns=t['cost_ns'], whole_ns=t['paid_ns'],
               offer_ns=n*TICK, goal=t['packets'][n-1]['cut'], cut=p['cut'],
               effective_route=tuple(b['effective'] for b in t['packets'][:n]),
               command_sha256=digest, registration=None, registered=False,
               issued=False, authorized=False, static_stop_verified=True)
    first = dict(p, route_id=route_id,token=token, start_ns=(i+1)*TICK,
                 end_ns=(i+2)*TICK, wire=wire.digest(p['parts']), command_sha256=digest,
                 paid_ns=TICK, issued=False, authorized=False, stop_verified=True, failed_checks=())
    # N84 packet stamps are absolute in the first view; t.packets stay relative.
    for obj, want in ((view,exp),(view['first'],first)):
        for k,v in want.items():
            need(k in obj and repr(obj[k])==repr(v), 'changed view field '+k)
    return t
