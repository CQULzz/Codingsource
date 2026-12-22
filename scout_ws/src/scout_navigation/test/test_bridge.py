"""Exercise the optional exploration timing bridge using a registered off-grid pose."""
import json

import pytest

from scout_navigation.engine import Engine
from test_navigation import packet


def test_legacy_exploration_interface_and_unchanged_pair(monkeypatch):
    exploration = pytest.importorskip("scout_exploration")
    decide = exploration.decide
    def endpoint_only(m,g,*,policy):
        return decide(m,g,policy=policy)
    results=[]
    for chooser in (decide,endpoint_only):
        monkeypatch.setattr(exploration,"decide",chooser)
        e=Engine(mode="exploration",policy="pair")
        e.ingest(*packet(48))
        row=e.plan()
        assert row["ok"] and row["ingress"]=="+R-"
        results.append((row["word"],row["target"],row["exploration_choice"],row["successor"]))
    assert results[0]==results[1]


def test_physical_ingress_charged_in_optional_controller_timing():
    path_value = pytest.importorskip("scout_exploration.path_value")
    e=Engine(mode="exploration",policy="pair_path_ticks")
    e.ingest(*packet(48))
    row=e.plan()
    json.dumps(row,allow_nan=False)
    assert row["ok"] and row["ingress"]=="+R-"
    choice=row["exploration_choice"]
    details=choice["route_audit"]
    assert details["scope"]=="with_ingress" and details["ingress_ticks"]==5
    assert details["ingress_nominal_ns"]==240729821
    assert choice["next_goal"] is None
    _,ticks,_=path_value.samples(e.mission.root,e.decision["plan"]["word"])
    assert choice["control_ticks"]==ticks+5
    assert choice["total_ns"]==(ticks+5)*100000000
    assert e.word==e.bridge["word"]+e.decision["plan"]["word"]
