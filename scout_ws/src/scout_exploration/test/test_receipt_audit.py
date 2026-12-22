"""Checks on the archived 39 s controller trace, without ROS or a mission replay."""
from collections import Counter
import json
from pathlib import Path

import pytest

from receipt_audit import POLICIES, audit, complete_lines, decision


DATA=Path(__file__).resolve().parents[3]/"evidence"
STUDY=DATA/"exploration/path_ticks_study"
TRIAL=DATA/"sim/path_ticks.AQnGQM55"


def require_closed(*arms):
    if not (STUDY/"checked.json").is_file() or any(
            not (TRIAL/p/"sweep.json").is_file() for p in arms):
        pytest.skip("requires the sealed path_ticks recordings")


def test_observed_timing_and_stop():
    require_closed(POLICIES[0])
    report=audit(STUDY,TRIAL)["arms"][POLICIES[0]]
    assert report["primary_final"] and report["verified_controls"]==389
    assert report["twice_cell_sum"]==33016308 and report["last_cells"]==71096
    assert report["longest_idle"]== (1,22,22) and report["pivot_ticks"]==63
    assert report["first_outside_prior"]==[81,103,103]
    assert [(r["version"],r["arrived"]) for r in report["decisions"]]==[
        (1,22),(22,85),(85,196),(196,314),(314,None)]
    final=report["decisions"][-1]
    assert final["outcome"]=="censored" and (final["checked_steps"],final["first_ticks"])==(76,119)


@pytest.mark.parametrize("mutation",["duplicate","ticks","index","failure"])
def test_reject_inconsistent_ranking(mutation):
    policy=POLICIES[1]
    require_closed(policy)
    rows=complete_lines(TRIAL/policy/"feedback/trajectory.jsonl")
    x=next(p["source_status"] for p in rows if p["source_version"]==22)
    item,cmds=decision(x,policy)
    assert len(cmds)==63 and item["ranked_pairs"]==6
    a=x["exploration_choice"]["route_audit"]
    row=next(r for r in a["ordered"] if r[1])
    if mutation=="duplicate":
        a["ordered"].insert(a["ordered"].index(row),row)
    if mutation=="ticks":
        row[2]+=1
    if mutation=="index":
        row[0]=-1
    if mutation=="failure":
        a["failures"][0]["start"]=a["menu"]["first"][row[0]][0]
    with pytest.raises(ValueError):
        decision(x,policy)


def test_proposal_accounting():
    require_closed(*POLICIES)
    result=audit(STUDY,TRIAL)
    assert all(r["primary_final"] for r in result["arms"].values())
    for key,row in result["comparisons"].items():
        assert row["both_complete"]
        if row["common_input"] and row["first_dispatch_fork"] is None:
            assert row["first_changed_control_entity"] is None
            assert not any(row["delta"].values()),key
    prefix=result["comparisons"][POLICIES[2]+" minus "+POLICIES[1]]
    joined=result["paired_proposals"]
    if prefix["common_input"]:
        matched=sum(d["searches"] for d in result["arms"][POLICIES[2]]["decisions"]
                    if d["version"]<=prefix["through"])
        assert joined["attempts"]==sum(joined["by_outcome"].values())==matched
    else:
        assert joined is None


def test_geometry_and_terrain_failures_are_distinct():
    require_closed(*POLICIES)
    path=DATA/"exploration/path_ticks_receipts/geometry.json"
    if not path.is_file():
        pytest.skip("requires the geometric timing audit")
    report=audit(STUDY,TRIAL)
    actual=report["paired_proposals"]["rows"]
    geom=json.loads(path.read_text())
    assert geom["trajectory_sha256"]==report["arms"][POLICIES[1]]["trajectory_sha256"]
    offered={(r["version"],q["i"],tuple(q["goal"])):q for r in geom["snapshots"] for q in r["offered"]}
    assert len(actual)==len(offered)==24
    excluded=Counter()
    for row in actual:
        q=offered[row["version"],row["first_index"],tuple(row["goal"])]
        assert row["start"]==q["start"]
        assert q["bound"]<=q["fastest_geometry_ticks"]<=q["nominal_choice_ticks"]
        if row["verified_ticks_gain"]:
            assert q["bound"]<=row["verified_ticks_gain"][0]
        if q["bound"]>150:
            excluded[row["verification"]]+=1
    assert excluded=={"hybrid_budget":10,"verified_over_horizon":1}
    assert sum(q["restored_geometrically"] for q in offered.values())==1
