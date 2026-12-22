"""Run the pre-registered, prefix-only, CPU single-state evaluation. Never run ROS."""
from inputs import (CASES, HERE, OUT, PINS, SEAL, T, MeteredLayer, compact, quantize,
                    sha, states)
from planar import MODES, astar, scalar_map
from posterior import cold, connect_goal, fixed_dp, preview, sweep_audit
from scout_navigation.engine import ingress
from scout_navigation.motion import geometry
from scout_navigation.work import BudgetExhausted
import argparse
import json
import re
import sys
import time
from collections import Counter
from contextlib import contextmanager
import numpy
import scipy


def clock():
    return time.perf_counter_ns(), time.process_time_ns()


def elapsed(t):
    wall, cpu = clock()
    return dict(wall_ns=wall-t[0], cpu_ns=cpu-t[1])


def persist(path, value):
    with path.open('xb') as f:
        f.write(compact(value)+b'\n')


def trial(m, measured, goal, info, mode, folder):
    cold()
    tag = f"{info['case']}_v{info['v']}_{mode}"
    row = dict(tag=tag, mode=mode, ok=False, state=info, executed=False, stages={})
    timing = dict(tag=tag, phases={})
    layer = None
    current = None

    @contextmanager
    def stage(label):
        nonlocal current
        current = label
        r, f = (layer.requests, layer.fresh) if layer else (0, 0)
        start = clock()
        try:
            yield
        finally:
            timing['phases'][label] = elapsed(start)
            if layer:
                row['stages'][label] = dict(requests=layer.requests-r, fresh=layer.fresh-f)
    def finish(status):
        row.update(status=status, work=layer.report(), end_stage=current)
        assert sum(s['requests'] for s in row['stages'].values()) == layer.requests
        assert sum(s['fresh'] for s in row['stages'].values()) == layer.fresh
        assert layer.fresh <= layer.requests <= layer.limit
        timing['total'] = elapsed(started)
        return row, timing
    started = clock()
    try:
        with stage('layer_ingress'):
            layer = MeteredLayer(m, 16384)
            bridge, why = ingress(layer, measured)
            layer.snapshot()
            row.update(bridge=bridge, ingress_rejection=why)
        if not bridge:
            return finish('ingress_rejected')
        root = bridge['root']
        target = (*quantize(goal), info['terminal_gear'])
        row['target'] = target
        with stage('scalar_map'):
            cost, origin, meta, lookup = scalar_map(m, mode)
            row['map'] = meta
            assert meta['counts']['supported'] == len(layer.support)
        with stage('astar'):
            path, search = astar(cost, origin, root[:2], target[:2])
            row['search'] = search
        if path is None:
            return finish(search['status'])
        with stage('freeze_xy'):
            digest = sha(compact(path))
            # Write exact compact XY bytes *before* any posterior or terminal query.
            with (folder/(tag+'.xy.json')).open('xb') as f:
                f.write(compact(path))
            samples = lookup(path)
            row.update(xy_sha256=digest, samples_d_C_R_source=samples,
                       sources=dict(Counter(r[-1] for r in samples)),
                       min_clearance_m=min(r[0] for r in samples))
        with stage('endpoints'):
            hard = None
            if info['sim_prior']:
                body = geometry((0., 0.), (*goal, 0), (0., 0.))[0]
                hard = min((q for q in body if q in m.hard), default=None)
            row['endpoints'] = dict(goal_hard=hard, root=layer.check(root, 'S'),
                                    goal=layer.check(target, 'S'))
        if hard is not None:
            return finish('goal_hard_obstacle')
        if any(row['endpoints'][s][0] != 'ok' for s in ('root', 'goal')):
            return finish('unsupported_pose')
        with stage('fixed_dp'):
            row['dp'] = {}
            plan = fixed_dp(layer, root, target, path, digest, row['dp'])
            row['plan'] = plan
        if not plan:
            return finish('fixed_xy_rejected')
        with stage('atomic_replay'):
            proof = layer.replay(root, plan['word'], audit=True)
            row['proof'] = proof
        if not proof['ok']:
            return finish('atomic_rejected')
        assert (proof['end'], proof['ns']) == (plan['end'], plan['ns'])
        with stage('egress'):
            route = connect_goal(layer, bridge, plan, goal, target[3])
            row['route'] = route
        if route['status'] != 'connected':
            return finish(route['status'])
        with stage('continuous_audit'):
            row['sweep'] = sweep_audit(layer, route)
        if not row['sweep']['ok']:
            return finish('continuous_rejected')
        with stage('first_control_preview'):
            row['preview'] = preview(layer, measured, route)
        if not row['preview']['ok']:
            return finish('preview_rejected')
        row['ok'] = True
        return finish('offline_verified')
    except BudgetExhausted:
        return finish('action_budget')


def source():
    return {p.name: sha(p.read_bytes()) for p in sorted(HERE.glob('*.py'))}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', required=True, help='New immediate child of evidence/garage/planar_reference_01')
    args = p.parse_args()
    assert re.fullmatch('[A-Za-z0-9_-]+', args.out)
    folder = OUT/args.out
    folder.mkdir()
    manifest = dict(registration=sha((OUT/'REGISTERED.md').read_bytes()), pinned=PINS,
                    seal=sha(SEAL.read_bytes()), source=source(), cases=CASES, modes=MODES,
                    python=sys.version, numpy=numpy.__version__, scipy=scipy.__version__)
    persist(folder/'sources.json', manifest)
    with (folder/'results.jsonl').open('xb') as output, (folder/'timings.jsonl').open('xb') as times:
        for case in CASES:
            before = clock()
            for m, measured, goal, info, binding in states(case):
                delta = elapsed(before)
                times.write(compact(dict(prefix_through=info['v'], case=case, ingest_since_previous=delta))+b'\n')
                persist(folder/f"{case}_v{info['v']}.bindings.json", binding)
                for mode in MODES:
                    row, cost = trial(m, measured, goal, info, mode, folder)
                    output.write(compact(row)+b'\n')
                    times.write(compact(cost)+b'\n')
                    output.flush()
                    times.flush()
                    print(row['tag'], row['status'], row.get('search', {}).get('expanded'),
                          row['work']['requests'], row.get('dp', {}).get('exhausted'),
                          f"{cost['total']['cpu_ns']/1e6:.1f} ms CPU", flush=True)
                before = clock()
    assert source() == manifest['source']
    assert not ({'rclpy','cupy','torch'} & set(sys.modules))
    rows = [json.loads(l) for l in (folder/'results.jsonl').read_bytes().splitlines()]
    assert len(rows) == len(set(r['tag'] for r in rows)) == 18
    persist(folder/'complete.json', dict(count=len(rows), statuses=dict(Counter(r['status'] for r in rows)),
                                         hashes={f.name: sha(f.read_bytes()) for f in sorted(folder.iterdir())}))


if __name__ == '__main__':
    main()
