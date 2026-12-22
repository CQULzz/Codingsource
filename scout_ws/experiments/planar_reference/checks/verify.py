"""Second implementation for audit only. Never called by run.py or used to steer A*."""
import argparse
import json
import math
from pathlib import Path
import re
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from inputs import CASES, OUT, T, compact, sha, states
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scout_navigation.terrain import Layer
from scout_navigation.motion import angle
from scout_navigation.engine import check_motion, ingress


def reconstruction(m, layer, meta):
    """Independent distance computation via forbidden boundary vertices and midpoints."""
    ox, oy = meta['origin']
    shape = tuple(meta['shape_yx'])
    x, y = np.array(list(layer.support), dtype=int).T
    u, v = x-ox, y-oy
    good = np.zeros(shape, bool)
    good[v, u] = True
    assert len(x) == meta['counts']['supported']
    padded = np.pad(good, 1)
    # Each closest forbidden point is on an interface with a supported square.
    # Collect the three half-step nodes of each exposed side, in integer units.
    pieces = []
    for dx, dy in ((1,0),(-1,0),(0,1),(0,-1)):
        border = ~padded[v+1+dy, u+1+dx]
        a, b = 2*u[border]+dx, 2*v[border]+dy
        for t in (-1, 0, 1):
            pieces.append(np.column_stack((a+t*dy, b+t*dx)))
    boundary = np.unique(np.concatenate(pieces), axis=0)
    d = cKDTree(boundary).query(np.column_stack((2*u, 2*v)), workers=1)[0]*.02
    clearance = np.zeros(shape)
    clearance[v, u] = d
    allowed = clearance > .37
    assert int(allowed.sum()) == meta['counts']['allowed']
    # Read through the public cell interface and aggregate independently.
    rows = {}
    for a, b in zip(x.tolist(), y.tolist()):
        q = a, b
        if q in m.direct and q in m.scores:
            scores = tuple(map(float, m.scores[q]))
            rows[q] = 1.-sum(scores)/8, 1.-min(scores), 'measured_scored'
        elif q in m.prior and q not in m.veto:
            rows[q] = 0., 0., 'prior_missing_score' if q in m.direct else 'prior_support'
        else:
            assert q in m.direct and q not in m.scores
            rows[q] = 1., 1., 'missing_off_prior'
    return (ox, oy), clearance, rows, len(boundary)


def independent_xy(common, path, result):
    (ox, oy), d, rows, _ = common
    y, x = np.nonzero(d > .37)
    ids = np.full(d.shape, -1, int)
    ids[y, x] = np.arange(len(x))
    assert x.min()>0 and x.max()+1<d.shape[1] and y.min()>0 and y.max()+1<d.shape[0]
    risk = np.zeros(len(x))
    if result['mode'] != 'geometry':
        k = ('mean','minimum').index(result['mode'])
        risk[:] = [rows[i+ox, j+oy][k] for i, j in zip(x.tolist(), y.tolist())]
    C = np.exp(-((d[y, x]-.37)/(math.sqrt(.485**2+.37**2)-.37)))
    weights = 1. + np.maximum(C, risk)
    a, b, w = [], [], []
    for dx, dy in ((1,0),(0,1),(1,1),(1,-1)):
        dest = ids[y+dy, x+dx]
        valid = (dest >= 0) & (ids[y, x+dx] >= 0) & (ids[y+dy, x] >= 0)
        s, t = np.nonzero(valid)[0], dest[valid]
        a.extend([s,t])
        b.extend([t,s])
        metres = .04*math.hypot(dx, dy)
        w.extend([metres*weights[t], metres*weights[s]])
    graph = csr_matrix((np.concatenate(w), (np.concatenate(a), np.concatenate(b))), shape=(len(x), len(x)))
    walk, largest = [], 0.
    for (i, j), sample in zip(path, result['samples_d_C_R_source'], strict=True):
        n = ids[j-oy, i-ox]
        assert n >= 0 and sample[3] == rows[i, j][2]
        err = np.abs(np.array(sample[:3]) - [d[j-oy, i-ox], C[n], risk[n]]).max()
        largest = max(largest, float(err))
        walk.append(n)
    assert largest < 1.e-12 and len(walk) == result['search']['nodes']
    assert path[0] == result['bridge']['root'][:2] and path[-1] == result['target'][:2]
    arcs = np.asarray(graph[walk[:-1], walk[1:]]).ravel()
    assert np.all(arcs>0)
    minimum = float(dijkstra(graph, indices=walk[0], directed=True)[walk[-1]])
    assert max(abs(arcs.sum()-minimum), abs(result['search']['cost']-minimum)) < 1.e-10
    return dict(dijkstra=minimum, astar_gap=result['search']['cost']-minimum,
                max_sample_error=largest, valid_cells=len(x), directed_edges=int(graph.nnz))


def spin_closure(layer, labels):
    # At *one prescribed cell* relax all single-step turn arcs. Positive prices
    # imply a shortest rotation is simple. Never enqueue a neighbouring XY.
    labels = dict(labels)
    for _ in range(16):
        old = dict(labels)
        for u, (cost, word) in old.items():
            for c in '+-':
                if not layer.ok(u, c):
                    continue
                v, value = T.next_state(u, c), (cost+T.ns(u[2], c), word+c)
                if v not in labels or value < labels[v]:
                    labels[v] = value
        if labels == old:
            return labels
    raise AssertionError('rotation cycle in positive cost graph')


def independent_dp(layer, path, r):
    labels = {tuple(r['bridge']['root']): (0,'')}
    possible_gears = set()
    for index, step in enumerate(r['dp']['layers'], 1):
        assert step['step'] == index and step['terminal'] == (index == len(path))
        after = {}
        for u, (cost, word) in spin_closure(layer, labels).items():
            assert list(u[:2]) == path[index-1]
            if index == len(path):
                if list(u[:3]) == r['target'][:3] and layer.ok(u,'S'):
                    possible_gears.add(u[3])
                    if r['target'][3] in (u[3],None):
                        after[u] = cost, word
            else:
                for c in 'FR':
                    v = T.next_state(u,c)
                    if list(v[:2]) != path[index] or not layer.ok(u,c):
                        continue
                    value = cost+T.ns(u[2],c), word+c
                    if v not in after or value < after[v]:
                        after[v] = value
        assert {tuple(u):g for u,g in step['labels']} == {u:a[0] for u,a in after.items()}
        labels = after
        if not labels:
            assert index == r['dp']['exhausted'] and not r['ok'] and 'preview' not in r
            break
    if labels:
        assert r['ok'] and index == len(path)
        g, w, end = min((g,w,u) for u,(g,w) in labels.items())
        assert (g, w, list(end)) == (r['plan']['ns'], r['plan']['word'], r['plan']['end'])
        assert r['plan']['reproduced_xy_sha256'] == r['xy_sha256']
        assert r['route']['tail'] == '' and r['route']['gear'] == end[3]
    details = []
    for record in r['dp']['denials']:
        start = tuple(record['start'])
        for cmd in record['move'][:record['atom']]:
            assert layer.ok(start, cmd)
            start = T.next_state(start, cmd)
        assert list(start) == record['at']
        issue, key, _ = layer.check(start, record['cmd'])
        assert compact([issue, key]) == compact([record['reason'], record['key']])
        if record['step'] == r['dp'].get('exhausted'):
            cell = tuple(key[:2])
            details.append(dict(cmd=record['cmd'], at=start, issue=issue, key=key, hard=cell in layer.m.hard,
                                veto=cell in layer.m.veto, direct=cell in layer.m.direct))
    return dict(denials=len(r['dp']['denials']), last_step=index, terminal_gears=sorted(possible_gears),
                final_denials=details, optimum_word_checked=bool(labels))


def verify(source, repeated):
    manifests = []
    for folder in (source, repeated):
        seal = json.loads((folder/'complete.json').read_bytes())
        for name, digest in seal['hashes'].items():
            assert sha((folder/name).read_bytes()) == digest
        manifests.append({k:v for k,v in seal['hashes'].items() if k!='timings.jsonl'})
    assert manifests[0] == manifests[1]
    items = [json.loads(s) for s in (source/'results.jsonl').read_bytes().splitlines()]
    assert len(items) == 18
    report = dict(first=source.name, repeat=repeated.name, same_except_timing_and_completion=True,
                  matching_files=len(manifests[0]), results_sha256=manifests[0]['results.jsonl'],
                  auditor_sha256=sha(Path(__file__).read_bytes()), checked=[])
    for case in CASES:
        for m, measured, goal, info, prefix in states(case):
            layer = Layer(m)
            bridge, why = ingress(layer, measured)
            assert why is None
            selected = [r for r in items if r['state']['case'] == case and r['state']['v'] == m.version]
            assert [r['mode'] for r in selected] == ['mean','geometry','minimum']
            common = reconstruction(m, layer, selected[0]['map'])
            for r in selected:
                assert compact(info) == compact(r['state']) and compact(bridge) == compact(r['bridge'])
                raw = (source/(r['tag']+'.xy.json')).read_bytes()
                assert sha(raw) == r['xy_sha256'] and sha(compact(prefix)) == r['state']['prefix_sha256']
                path = json.loads(raw)
                xy = independent_xy(common, path, r)
                dp = independent_dp(layer, path, r)
                if r['ok']:
                    points = r['route']['points']
                    assert points[0] == list(measured[:3]) and math.dist(goal, points[-1]) < 1.e-9
                    ds, w = r['preview']['ds'], r['preview']['yaw']
                    assert check_motion(layer, measured, (ds,w))[0] == 'ok'
                    assert abs(ds) <= .06+1e-12 and abs(w) <= .12+1e-12 and not ds*w
                    total = sum(abs(angle(b[2]-a[2])) for a,b in zip(points,points[1:]))
                    assert abs(total-r['route']['abs_yaw_rad']) < 1.e-12
                report['checked'].append(dict(tag=r['tag'], boundary_points=common[3], xy=xy, fixed_dp=dp))
                print(r['tag'], xy['astar_gap'], dp['last_step'], dp['terminal_gears'], flush=True)
    assert len(report['checked']) == 18
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first', default='first')
    parser.add_argument('--repeat', default='repeat')
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    assert all(re.fullmatch('[a-zA-Z0-9_-]+', s) for s in vars(args).values())
    assert args.first != args.repeat
    result = verify(OUT/args.first, OUT/args.repeat)
    with (OUT/(args.out+'.json')).open('xb') as f:
        f.write(compact(result)+b'\n')
