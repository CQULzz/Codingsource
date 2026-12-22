"""Remove scanned-undriven interior sites while preserving evidence, terminals and controls."""
import argparse
from collections import Counter
from copy import copy
from hashlib import sha256
import json
from math import hypot
from pathlib import Path

from scout_navigation import lattice as T
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine, quantize
from scout_navigation.motion import template
from scout_navigation.refine import RepairRoadmap, turn_bound
from scout_navigation.roadmap import LINK, tile
from scout_navigation.storage import SIZE
from scout_navigation.terrain import Layer
from search_audit import run_search, timed, validate
from terminal_audit import terminal


def undriven(m, xy):
    x,y = xy
    return bool(m.tiles[x//SIZE,y//SIZE]["undriven"][y%SIZE,x%SIZE])


def build(m, remove):
    g = RepairRoadmap(m)
    if remove:
        delete = (g.unvisited if remove == "unvisited" else
                  {xy for xy in g.sites if undriven(m,xy)})
        g.sites = {xy:v for xy,v in g.sites.items() if xy not in delete}
        g.throats.difference_update(delete)
        g.unvisited = g.unvisited - delete
        g.bins.clear()
        for xy, site in g.sites.items():
            g.bins[tile(*xy)].append(site)
    return g


def trial(e, target, arm):
    m = copy(e.mission)
    m.layer, setup = timed(lambda: Layer(m))
    t = (*quantize(target), None)
    graph = None
    construction = dict(wall_ms=0.,cpu_ms=0.)
    if arm in ("all","unvisited","undriven"):
        graph, construction = timed(lambda:build(m,None if arm=="all" else arm))
    (result, stats), search = timed(lambda:run_search(arm,m,t,graph,200000))
    witness = dict(status=stats["status"],ok=False)
    path = []
    if result:
        witness = validate(e,m,target,t,result)
        if graph:
            plan = graph.solution[m.root,t]
            path = [dict(pose=u, unvisited=u[:2] in graph.unvisited,
                         undriven=undriven(m,u[:2])) for u in plan["waypoints"][1:-1]]
            assert all(q["pose"][:2] in graph.sites for q in path)
            if arm in ("unvisited","undriven"):
                assert not any(q[arm] for q in path)
    return dict(**witness,build=construction,setup=setup,planning=search,
                stats=stats,sites=len(graph.sites) if graph else 0,interior=path)


def run(folder, reference, reverse_cap=0):
    for h in range(16):
        for c in T.CMDS+"S":
            template(h,c)
        for goal_h in range(16):
            turn_bound((0,0,h,0),(1,1,goal_h,None))
    rows = [r for r in map(json.loads,reference.read_text().splitlines()) if r["kind"]=="page"]
    print(json.dumps(dict(kind="protocol",reference_sha256=sha256(reference.read_bytes()).hexdigest(),
        controlled="common recorded target is an explicit terminal, never eliminated; no sim prior",
        reverse_cap=reverse_cap,
        precheck="one isolated motion cache; charge the same reverse wall/CPU time to every arm, "
                 "including ablations; no positive hints or cached verdicts. Forward caps unchanged",
        all="RepairRoadmap; new graph each query, no edge/path cache shared",
        unvisited="remove centres farther from recorded poses than production visited-radius test",
        undriven="remove sites whose centre cell lies outside accumulated measured body sweep",
        hybrid4="direct integrated Hybrid A*, 4 cm closed set, 200000 expansion allowance",
        full_turn="direct full 4 cm A* with turn lower bound, 200000 expansion allowance",
        direct_2k="direct solution within 2000 expansions, same local expansion ceiling as 5x400",
        link_m=LINK*T.S,
        timing="one cold sample including full site generation in both ablations plus filtering, "
               "separate common motion layer and graph costs, no latency superiority claim")),flush=True)
    e = Engine()
    counts = Counter()
    for i in range(1,65):
        f = folder/f"frame_{i:04d}.npz"
        e.ingest(*load_packet(f))
        m = e.mission
        digest = sha256(f.read_bytes()).hexdigest()
        for row in rows:
            if row["version"] != i:
                continue
            assert digest == row["sha256"] and row["stamp_ns"] == m.ns
            target = row["results"]["repair"]["target"]
            if not target:
                counts["waiting_or_no_selection"] += 1
                continue
            t = quantize(target)
            if not e.bridge or not m.layer.ok(m.root) or not m.layer.ok(t):
                counts["blocked_common_entry_or_terminal"] += 1
                continue
            arms = ["all","unvisited","undriven","hybrid4","full_turn"]
            offset = i % len(arms)
            results = {}
            proof = None
            reverse = dict(wall_ms=0.,cpu_ms=0.)
            if reverse_cap:
                isolated = Layer(m)
                proof,reverse = timed(lambda:terminal(isolated,m.root[:3],t,cap=reverse_cap))
            for arm in arms[offset:]+arms[:offset]:
                if proof and proof["status"]=="closed_terminal_component":
                    zero=dict(wall_ms=0.,cpu_ms=0.)
                    result=dict(status="closed_terminal_component",ok=False,build=zero,planning=zero,
                                stats=dict(pops=0),interior=[])
                else:
                    result = trial(e,target,arm)
                result["charged"] = {k:reverse[k]+result["build"][k]+result["planning"][k] for k in reverse}
                if arm in ("hybrid4","full_turn"):
                    result["direct_2k"] = result["ok"] and result["stats"]["pops"] <= 2000
                results[arm] = result
            baseline = results["all"]
            direct = results["full_turn"]
            if direct["ok"]:
                for sample in results.values():
                    if sample["ok"]:
                        assert direct["lattice_cost_ns"] <= sample["lattice_cost_ns"]
            # Terminal insertion is identical even when the target is a removed site.
            d = hypot(t[0]-m.root[0],t[1]-m.root[1])
            counts["searched"] += 1
            print(json.dumps(dict(kind="case", stream=row["stream"],version=i, stamp_ns=m.ns,
                    goal=target,grid_start=m.root,grid_goal=t,xy_distance_m=d*T.S,
                    terminal_proof=proof,precheck=reverse,
                    beyond_link=d>LINK,input_sha256=digest,results=results),allow_nan=False),flush=True)
    print(json.dumps(dict(kind="summary",counts=counts)),flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("reference",type=Path)
    p.add_argument("--terminal-precheck",type=int,default=0)
    a = p.parse_args()
    if a.terminal_precheck<0:
        p.error("reverse vertex cap must be nonnegative")
    run(a.folder,a.reference,a.terminal_precheck)
