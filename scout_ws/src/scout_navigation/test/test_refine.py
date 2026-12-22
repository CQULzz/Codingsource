"""Regression for optional 4 cm recovery and offline cost improvement."""
from itertools import product
from math import atan2, pi

import pytest

from scout_navigation import lattice as T
from scout_navigation.connect import bucket, hit
from scout_navigation.engine import Engine, quantize
from scout_navigation.refine import RepairRoadmap, RefinedRoadmap, turn_bound
from scout_navigation.roadmap import Roadmap
from scout_navigation.terrain import world

from test_navigation import packet


def test_bound_does_not_overprice_feasible_words():
    # Enumerate short legal motions independent of terrain. Any real cost
    # must dominate the lower bound, including reversals and wrapped turns.
    for h in range(16):
        start = (11,-3,h,-1)
        for word in product(T.CMDS, repeat=4):
            actual, u = 0, start
            for c in word:
                actual += T.ns(u[2],c)
                u = T.next_state(u,c)
            assert 0 <= turn_bound(start,u) <= actual


def test_recovery_is_explicit_and_preserves_direction_and_gear():
    with pytest.raises(ValueError):
        Engine(search_profile="refined")
    target = (1.92,1.92,atan2(1,2))
    baseline, repair = Engine(), Engine(search_profile="repair")
    for e in (baseline,repair):
        e.goal = target
        e.ingest(*packet(36))
    assert type(baseline.graph) is Roadmap
    assert type(repair.graph) is RepairRoadmap
    assert baseline.plan()["status"] == "hybrid_budget"
    result = repair.plan()
    assert result["ok"] and result["search_profile"] == "repair"
    assert result["repair_connections"] and not result["swept_unsupported_cells"]
    assert result["planned_end"] == pytest.approx(target)
    for edge in repair.graph.edges.values():
        if "refinement" in edge:
            assert edge["hybrid"]["aliases"] > 0
            assert edge["hybrid"]["pops"] + edge["refinement"]["pops"] <= 400
            assert hit(edge["end"],edge["target"])
    labels = {bucket(world((8,42,h)),h,g) for h in range(16) for g in (-1,0,1)}
    assert len(labels) == 48
    layer = repair.mission.layer
    assert layer.why((8,42,4,1),"-")[0] == "direction"
    assert layer.ok((8,43,4,1),"-")
    exact = RefinedRoadmap(repair.mission).plan(quantize(target))
    assert exact["ok"] and exact["ns"] <= repair.result["ns"]
    assert repair.plan()["stats"]["cache_hit"]
    repair.ingest(*packet(37))
    assert not repair.graph.solution and not repair.graph.edges
    assert repair.graph.feedback
    with pytest.raises(ValueError):
        layer.current()
    assert not repair.plan()["stats"].get("cache_hit")


def test_repair_off_grid_goal_and_later_rejection():
    e = Engine(search_profile="repair")
    e.ingest(*packet(48))
    e.goal = (.08,4.37,1.56)
    assert e.plan()["planned_end"] == pytest.approx(e.goal)
    e.goal = (.083,4.373,1.61)
    assert e.plan()["status"] == "unsafe_egress"
    assert not e.path and not e.word
    e.goal = (.08,4.36,pi/2)
    assert e.plan()["ok"]
    e.ingest(*packet(54))
    refused = e.plan()
    assert not refused["ok"] and not e.path and not e.word
