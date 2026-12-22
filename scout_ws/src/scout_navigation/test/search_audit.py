"""Offline paired search comparison on chronological registered HT packets.

Use separate map-local motion checks, identical operators, gear labels, measured
ingress and continuous terminal pose. No oracle route, prior, or dispatch.
"""
import argparse
from collections import Counter
from copy import copy
from hashlib import sha256
from heapq import heappop, heappush
from inspect import signature
import json
from math import dist, pi
from pathlib import Path
from time import perf_counter_ns, process_time_ns

from readers import enumerate_readers
from scout_navigation import lattice as T
from scout_navigation.audit import load_packet
from scout_navigation.connect import consistent, hit, hybrid, integrate, lower, quick
from scout_navigation.engine import Engine, egress, quantize, render_route, swept_cells
from scout_navigation.motion import angle, centre, template
from scout_navigation.roadmap import Roadmap
from scout_navigation.refine import RepairRoadmap, RefinedRoadmap, turn_bound
from scout_navigation.terrain import Layer


def fine_hybrid(layer, s, t, cap):
    """N71 direct Hybrid A* with 4 cm closed labels, no 8 cm aliases.

    Preserve the online integrator, terminal shots, early exit, tie ordering,
    costs and controls. For aligned states the verified 4 cm index is exact.
    """
    q = [(lower(s,t), 0, 0, s, layer.world(s[:3]), "")]
    best = {s: 0}
    serial = checked = shots = pops = 0

    def finish(status, answer=None):
        return answer, dict(status=status, pops=pops, checked=checked, shots=shots,
                            closed_labels=len(best), bin_m=T.S, cap=cap)

    while q:
        _, neg, _, u, xyz, word = heappop(q)
        g = -neg
        if best[u] != g:
            continue
        if hit(u,t):
            return finish("landed", (g,(word,)))
        if pops >= cap:
            return finish("budget")
        pops += 1
        if (u[0]-t[0])*(u[1]-t[1]) == 0 or pops%8 == 1:
            a, record = quick(layer,u,t,elbows=False,limit=6)
            shots += record["tried"]
            checked += record["atom_checks"]
            if a:
                v, y = u, xyz
                for c in "".join(a[1]):
                    y = integrate(y,v[2],c)
                    v = T.next_state(v,c)
                    consistent(layer,y,v)
                assert hit(v,t)
                return finish("shot", (g+a[0],(word,)+a[1]))
        for c in T.CMDS:
            checked += 1
            if not layer.ok(u,c):
                continue
            y, v = integrate(xyz,u[2],c), T.next_state(u,c)
            consistent(layer,y,v)
            new = g+T.ns(u[2],c)
            if hit(v,t):
                return finish("landed", (new,(word+c,)))
            if new < best.get(v,10**30):
                best[v] = new
                serial += 1
                heappush(q,(new+lower(v,t),-new,serial,v,y,word+c))
    return finish("exhausted")


def full_astar(layer, s, t, cap, bound=lower):
    """N71 roads.astar over lazy atomic edges with the N39 operators.

    No position merging. As in N71, admissible translation + turn lower bound,
    exact integer edge costs, gear-aware labels and reopening on improvement.
    """
    best, prev = {s: 0}, {}
    q = [(bound(s,t), 0, s)]
    pops = examined = 0
    while q:
        _, neg, u = heappop(q)
        g = -neg
        if best[u] != g:
            continue
        if hit(u, t):
            route = []
            while u != s:
                u, c = prev[u]
                route.append(c)
            return (g, tuple(reversed(route))), dict(status="goal", pops=pops,
                       labels=len(best), checked=examined, cap=cap)
        if cap is not None and pops >= cap:
            return None, dict(status="budget", pops=pops, labels=len(best),
                              checked=examined, cap=cap)
        pops += 1
        for c in T.CMDS:
            examined += 1
            if not layer.ok(u, c):
                continue
            v = T.next_state(u, c)
            new = g + T.ns(u[2],c)
            if new < best.get(v, 10**30):
                best[v], prev[v] = new, (u,c)
                heappush(q, (new+bound(v,t), -new, v))
    return None, dict(status="exhausted", pops=pops, labels=len(best),
                      checked=examined, cap=cap)


def run_search(method, m, t, graph, cap):
    s = m.root
    if graph is not None:
        p = graph.plan(t)
        stats = dict(p["stats"], status=p["status"],
                     hybrid_pops=sum(edge["hybrid"]["pops"] for edge in graph.edges.values()
                                     if edge["hybrid"]),
                     primitive_checks=sum(edge["cluster"]["atom_checks"]
                                          for edge in graph.edges.values()))
        refined = [e["refinement"] for e in graph.edges.values() if "refinement" in e]
        stats.update(alias_refinements=refined,
                     total_pops_local=stats["hybrid_pops"] + sum(r["pops"] for r in refined)
                                      + stats.get("quality",{}).get("pops",0))
        assert stats["total_pops_local"] <= 2000 and stats["hybrid_calls"] <= 5
        assert stats["connected"] <= 36 and stats["astar_pops"] <= 3500
        return ((p["ns"], (p["word"],)) if p["ok"] else None), stats
    if method == "hybrid":
        return hybrid(m.layer, s, t, cap=cap)
    if method == "hybrid4":
        return fine_hybrid(m.layer, s, t, cap)
    return full_astar(m.layer, s, t, cap, turn_bound if method == "full_turn" else lower)


def validate(e, m, goal, t, answer):
    price, parts = answer
    atoms = "".join(parts)
    proof = m.layer.replay(m.root, atoms, audit=True)
    assert proof["ok"] and hit(proof["end"],t) and proof["ns"] == price
    plan = dict(start=m.root, end=proof["end"], word=atoms)
    points, word = render_route(e.bridge, plan)
    extra, tail, why = egress(m.layer, points[-1], goal)
    if why is not None:
        return dict(ok=False, status="unsafe_egress", why=why)
    points.extend(extra)
    word += tail
    assert dist(points[-1][:2],goal[:2]) < 1.e-8 and abs(angle(points[-1][2]-goal[2])) < 1.e-8
    independent = set()
    for a,b,c in zip(points,points[1:],word):
        independent.update(enumerate_readers(a,b,c))
    readers = set()
    body = swept_cells(points, word, readers)
    assert independent == readers
    assert all(q in m.direct and q not in m.veto for q in body)
    assert all(key[:2] in m.direct and centre(key) in m.direct for key in readers)
    reason, _, margin = m.layer.gates(independent)
    assert reason == "ok" and not m.prior
    length = sum(dist(a[:2], b[:2]) for a,b in zip(points,points[1:]))
    yaw = sum(abs(angle(b[2]-a[2])) for a,b in zip(points,points[1:]))
    return dict(ok=True, status="verified", word=word, end=points[-1], lattice_cost_ns=price,
                length_m=length, rotation_rad=yaw, nominal_cost_s=length+yaw*2/pi,
                gates=len(independent), margin=margin, swept_direct=len(body))


def timed(f):
    start, cpu = perf_counter_ns(), process_time_ns()
    value = f()
    return value, dict(wall_ms=(perf_counter_ns()-start)*1.e-6, cpu_ms=(process_time_ns()-cpu)*1.e-6)


def paired(e, goal, cap, trial=0):
    """Construct independent empty motion caches, then repeat with verdicts only."""
    m = e.mission
    t = (*quantize(goal), None)
    common = dict(goal=goal, measured=e.measured, grid_start=m.root, grid_goal=t,
                  stamp_ns=m.ns, version=m.version, ingress=e.bridge["word"] if e.bridge else None)
    if not e.bridge:
        return dict(common, status="unsafe_ingress", why=e.why)
    if not m.layer.ok(m.root) or not m.layer.ok(t):
        return dict(common, status="unsupported_pose",
                    why=m.layer.why(m.root if not m.layer.ok(m.root) else t,"S"))
    results = {}
    sparse = {"roadmap":Roadmap, "repair":RepairRoadmap, "refined":RefinedRoadmap}
    methods = list(sparse) + ([] if cap is None else ["hybrid", "hybrid4", "full", "full_turn"])
    k = (m.version+trial)%len(methods)
    for method in methods[k:]+methods[:k]:
        sample = {}
        clone = copy(m)
        clone.layer, layer_t = timed(lambda: Layer(clone))
        # Keep validation out of both search caches. Recompute the full physical word.
        for warm in (False, True):
            if method in sparse:
                kind = sparse[method]
                graph, build = timed(lambda: kind(clone))
            else:
                graph, build = None, dict(wall_ms=0.,cpu_ms=0.)
            before = len(clone.layer.cache)
            (answer, stats), latency = timed(lambda: run_search(method,clone,t,graph,cap))
            after = len(clone.layer.cache)
            if answer:
                outcome, verify_time = timed(lambda: validate(e, m, goal, t, answer))
            else:
                outcome, verify_time = dict(ok=False, status=stats["status"]), None
            result = dict(**outcome, search=stats, build=build, planning=latency,
                          verdicts_before_search=before, verdicts_after_search=after,
                          independent_validation=verify_time)
            if not warm:
                result["layer_setup"] = layer_t
            sample["warm" if warm else "cold"] = result
        for key in ("status", "word", "lattice_cost_ns"):
            assert sample["cold"].get(key) == sample["warm"].get(key)
        results[method] = sample
    if "full" not in results:
        return dict(common, status="searched", results=results)
    exact = results["full"]["cold"]
    other = results["full_turn"]["cold"]
    if exact["ok"] and other["ok"]:
        assert exact["lattice_cost_ns"] == other["lattice_cost_ns"]
    for both in results.values():
        candidate = both["cold"]
        if exact["ok"] and candidate["ok"]:
            assert exact["lattice_cost_ns"] <= candidate["lattice_cost_ns"]
        if exact["status"] == "exhausted":
            assert not candidate["ok"]
    return dict(common, status="searched", results=results)


def run(folder, pages, cap, repeats=1):
    for h in range(16):
        for c in T.CMDS+"S":
            template(h,c)
        for goal_h in range(16):
            lower((0,0,h,0),(1,1,goal_h,None))
            turn_bound((0,0,h,0),(1,1,goal_h,None))
    assert pages <= 55
    engine = Engine("auto")
    fixed = (.08,4.36,pi/2)
    hashes = []
    counts = {"fixed":Counter(), "locked":Counter()}
    spec = dict(kind="protocol", repeats=repeats, scope="paired fixed-trajectory observation audit only",
                upstream="148492cf03e90329860222953e7e7b20821829c6 research/navigation/s02/n71/roads.py",
                sparse={k:v.default for k,v in signature(Roadmap.plan).parameters.items()
                        if k in ("max_edges","max_hybrid","hybrid_cap","astar_cap")},
                repair="refine only alias-exhausted connectors with remaining expansion allowance",
                refined="8 cm alias repair and bounded 4 cm cost improvement; same sparse budget",
                full_turn="exact 4 cm A* using the same two-axis turn lower bound as refinement",
                direct_hybrid_cap=cap, full_cap=cap, grid_m=T.S, hybrid_bucket_m=.08,
                hybrid4_bucket_m=T.S,
                headings=16, controls=T.CMDS, no_prior=True, direct_shots=True,
                cache="Static geometry prewarmed. Cold and warm mean map-specific motion verdicts only. "
                      "Roadmap rebuilt for both. No path/edge memo and no history passed to any planner.",
                costs="Stage wall and process CPU milliseconds. Common ingestion/ingress and selector excluded. "
                      "Nominal cost = metres + absolute turn radians * 2/pi; not actual elapsed driving time.",
                selection="Fixed 1-48. Separate causal auto selector first locks a common goal; evaluate through 55.")
    print(json.dumps(spec),flush=True)
    for page in range(1,pages+1):
        source = folder/f"frame_{page:04d}.npz"
        hashes.append(sha256(source.read_bytes()).hexdigest())
        engine.ingest(*load_packet(source))
        if not engine.target_locked:
            engine.plan()
        for profile, goal in (("fixed",fixed if page <= 48 else None),
                              ("locked",engine.goal if engine.target_locked else None)):
            if goal is None:
                continue
            row = paired(engine,goal,cap)
            if row["status"] == "searched":
                for trial in range(1,repeats):
                    repeat = paired(engine,goal,cap,trial)
                    for method,values in repeat["results"].items():
                        for cache,sample in values.items():
                            initial = row["results"][method][cache]
                            for key in ("status","word","search","swept_direct","gates"):
                                assert initial.get(key) == sample.get(key)
                            initial.setdefault("repeats",[]).append(
                                {q:sample[q] for q in ("build","planning","independent_validation")})
            counts[profile][row["status"]] += 1
            print(json.dumps(dict(kind="case", profile=profile, **row),allow_nan=False),flush=True)
    print(json.dumps(dict(kind="summary",inputs=hashes,counts=counts),allow_nan=False))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--pages", type=int, default=55)
    p.add_argument("--cap", type=int, default=200000, help="expansions for each direct search")
    p.add_argument("--sparse-only",action="store_true")
    p.add_argument("--repeats",type=int,default=1)
    args = p.parse_args()
    run(args.folder,args.pages,None if args.sparse_only else args.cap,args.repeats)
