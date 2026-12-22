"""No simulator or DDS. Exercise archived exploration receipts at their original stamps."""
import json
from pathlib import Path
from functools import lru_cache

import pytest
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from scout_bringup.mission_display import MissionDisplay, MeasuredHistory, exploration_lines
from scout_navigation.messages import exploration_markers


ROOT = Path(__file__).resolve().parents[3]/"evidence/sim"
TRIAL = "path_ticks.AQnGQM55"
OLDER = "indoor_explorelongrvizcmu01"


@lru_cache(maxsize=4)
def archive(name):
    run = ROOT/name/"audit.jsonl"
    if not run.is_file():
        pytest.skip(f"Needs the recorded simulation at {run}")
    with run.open() as stream:
        return {r["result"]["version"]: r["result"] for r in map(json.loads, stream)
                if r["topic"]=="navigation_status"}


def recorded_decision(row):
    choice = row.get("exploration_choice")
    decision = dict(choice=choice)
    audit = choice.get("route_audit") if choice else None
    if audit and "menu" in audit:
        menu = audit["menu"]
        decision.update(root=menu["root"], failures=audit["failures"],
                        candidates=[{"goal": e[0]} for e in menu["first"]])
    return decision


def layers(row):
    head = Header(frame_id="map")
    head.stamp.sec, head.stamp.nanosec = divmod(row["stamp_ns"], 10**9)
    result = exploration_markers(head, recorded_decision(row), .13)
    assert len({x.ns for x in result.markers}) == len(result.markers)
    assert all(x.header == head and (x.action == Marker.ADD) == bool(x.points) for x in result.markers)
    return {x.ns: x.points for x in result.markers if x.action == Marker.ADD}


@pytest.mark.parametrize("arm", ["pair", "approx", "rate"])
def test_identical_measured_curves_are_independent_of_ranking(arm):
    history = MeasuredHistory()
    report = archive(f"{TRIAL}/{arm}_path_ticks")
    reference = archive(f"{TRIAL}/rate_path_ticks")
    for i, row in report.items():
        history.update(row)
        assert history.samples[-1] == (reference[i]["stamp_ns"], reference[i]["measured_m2"])
    assert len(history.samples) == 389 and len(history.columns()) == 32
    assert history.samples[0] == (100_000_000, 3.8112)
    assert history.samples[-1] == (38_900_000_000, 113.7536)
    assert "113.75" in history.chart() and "38.9" in history.chart()
    assert "39.0" not in history.chart()
    text = "\n".join(exploration_lines(report[22]))
    assert "决策 v22" in text and "候选 4 姿态" in text and "首段超限 4" in text
    assert "选单站" in text and "后继设想" not in text
    assert ("核验 4/6" in text) == (arm == "pair")
    assert ("近似后继入选排序 6" in text) == (arm == "approx")
    assert exploration_lines(report[23]) == exploration_lines(report[22])


def test_two_headings_at_one_site_and_separate_budget_limit():
    row = archive(f"{TRIAL}/pair_path_ticks")[22]
    found = layers(row)
    points = found["exploration_candidates"]
    assert len(points) == 4 and len({(p.x,p.y) for p in points}) == 2
    assert len(found["selected_first_goal"]) == 14 and len(found["candidate_headings"]) == 18
    assert len(found["first_budget_limit"]) == 4*6  # exclude two failed follow-ups
    assert "first_pose_rejected" not in found and "verified_hypothesis_only" not in found
    assert "estimated_hypothesis_only" not in found
    assert "限内 2" in " ".join(exploration_lines(archive(f"{TRIAL}/pair_path_ticks")[85]))


def test_original_long_exploration_has_followups_but_no_full_menus():
    report = archive(OLDER)
    for i in (62,87,176):
        row = report[i]
        tags = layers(row)
        assert set(tags) == {"selected_first_goal", "verified_hypothesis_only"}
        assert "已核验未下发" in " ".join(exploration_lines(row))
        assert "首段超限" not in " ".join(exploration_lines(row))
        assert row["successor"]["target"] != row["target"]
    assert "verified_hypothesis_only" not in layers(report[281])
    cleared = exploration_markers(Header(), None, 0.).markers
    assert len(cleared)==8 and all(m.action == Marker.DELETE for m in cleared)


def test_coverage_uses_stamps_and_resets_on_rewind_or_manual_navigation():
    rows = archive(OLDER)
    chart = MeasuredHistory()
    for i in (1,2,2,5):
        chart.update(rows[i])
    assert len(chart.samples)==3
    assert chart.columns()==[rows[1]["measured_m2"], rows[2]["measured_m2"], None, None, rows[5]["measured_m2"]]
    assert "┊" in chart.chart()
    chart.update(rows[1])
    assert len(chart.samples)==1 and len(chart.columns())==1
    chart.update(dict(stamp_ns=rows[2]["stamp_ns"], status="waiting_goal"))
    assert not chart.chart()
    panel = MissionDisplay()
    lines = panel.lines(rows[62])
    assert any("后继设想" in x for x in lines)
    assert "等待连续位姿" in lines[-1]


def test_chart_repaints_latest_observation_once_for_new_reader():
    from types import SimpleNamespace
    from scout_bringup.audit import Audit

    rows = archive(OLDER)
    history = MeasuredHistory()
    history.update(rows[21])
    sent = []
    readers = 1
    node = SimpleNamespace(chart=history.chart(), chart_readers=0, repaint=False,
                           coverage=SimpleNamespace(get_subscription_count=lambda: readers,
                                                    publish=sent.append))
    Audit.refresh_chart(node)
    assert not sent
    history.update(rows[22])
    node.chart = history.chart()
    for _ in range(3):
        Audit.refresh_chart(node)
    assert sent == [history.chart()]
    readers += 1
    Audit.refresh_chart(node)
    Audit.refresh_chart(node)
    assert sent == [history.chart()]*2 and len(history.samples) == 2
    readers += 1
    Audit.refresh_chart(node)
    node.chart = None
    Audit.refresh_chart(node)
    assert len(sent) == 2
