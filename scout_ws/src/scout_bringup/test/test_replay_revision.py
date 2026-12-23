"""One held map may answer several goal requests. No test initializes ROS."""
from types import SimpleNamespace
from pathlib import Path

import pytest
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from scout_bringup.mission_display import MissionDisplay
from scout_navigation.messages import prior_marker
from scout_navigation.node import replay_revision


def test_revision_counter_and_exact_logged_time():
    ns = 1793178054169074774
    node = SimpleNamespace(last=ns)
    row = dict(version=22, stamp_ns=ns, map_ns=ns, status="verified", ok=True, word="F")
    display = MissionDisplay(True)
    for counter in range(3):
        row = dict(row, replay_revision=replay_revision(node))
        text = " ".join(display.lines(row))
        assert row["replay_revision"] == counter
        assert "图戳 1793178054.169074774" in text and ("初算" if not counter else f"重算 {counter}") in text
        assert "未执行计划" in text and "紫线为实录" in text
        assert text == " ".join(display.lines(row))
        node._view_revision, node._sent_map = counter, ns
    node.last += 1
    assert replay_revision(node) == 0
    reject = dict(row, stamp_ns=ns+1, status="input_rejected", unmatched_input=True, ok=False, word="")
    del reject["map_ns"], reject["replay_revision"]
    text = " ".join(display.lines(reject))
    assert "输入戳 1793178054.169074775" in text and "未接入" in text and "保留历史实测" in text
    assert "初算" not in text and "重算" not in text


def test_body_only_cells_and_clear():
    m = SimpleNamespace(prior={(1, 0), (2, 0), (0, 3)}, direct={(2, 0)}, veto={(0, 3)})
    h = Header(frame_id="map")
    mark = prior_marker(h, m, .18, [(1, 0), (2, 0), (0, 3), (3, 2)])
    clear = prior_marker(h, m, .18, [])
    assert mark.ns == clear.ns and mark.id == clear.id
    assert mark.action == Marker.ADD and clear.action == Marker.DELETE and not clear.points
    mark = deserialize_message(serialize_message(mark), Marker)
    assert mark.header == h and len(mark.points) == 1
    assert (mark.points[0].x, mark.points[0].y) == pytest.approx((.04, 0.))
    assert mark.type == Marker.POINTS and 0 < mark.scale.x <= .04


def test_no_accumulation_of_superseded_routes():
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/"rviz/scout.rviz").read_text())
    paths = [p for p in cfg["Visualization Manager"]["Displays"] if p["Class"].endswith("/Path")]
    assert len(paths) == 3 and all(p["Buffer Length"] == 1 for p in paths)
    assert {p["Topic"]["Value"] for p in paths} == {"/scout/path", "/scout/global_path", "/scout/trajectory"}

def test_last_map_repeated_goal_after_rejection():
    goal = (-.13, -5.56, -.3)
    view = MissionDisplay(True)
    row = dict(status="at_goal", version=43, ok=True, at_final_goal=True, word="",
               stamp_ns=1793178056264783859, replay_revision=1, requested_goal=goal)
    text = " ".join(view.lines(row))
    assert "实姿已与目标重合" in text and "未执行计划" not in text
    rejected = dict(status="input_rejected", version=43, ok=False, word="", stamp_ns=row["stamp_ns"], replay_revision=2)
    assert "已清空规划图层" in " ".join(view.lines(rejected))
    text = " ".join(view.lines(dict(row, replay_revision=3, status="hybrid_budget", ok=False, at_final_goal=False)))
    assert "重算 3" in text and "人工目标" in text and "无路径" in text
