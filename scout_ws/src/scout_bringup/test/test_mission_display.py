"""Cross-check RViz annotations against independent recorded ROS messages."""
from functools import lru_cache
import json
import math
from pathlib import Path

from nav_msgs.msg import Path as Route
import pytest
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from scout_bringup.mission_display import MissionDisplay, measured_change, selected_leg
from scout_navigation.messages import path


ROOT = Path(__file__).resolve().parents[3] / "evidence"
PROBE = "sim/indoor_door_probe01/audit.jsonl"


@lru_cache(maxsize=6)
def reports(source):
    file = ROOT / source
    if not file.is_file():
        pytest.skip(f"Local recording unavailable: {file}")
    with file.open() as events:
        return {r["result"]["version"]: r["result"] for r in map(json.loads, events)
                if r["topic"] == "navigation_status"}


def panel(source, **kwargs):
    display = MissionDisplay(**kwargs)
    return {i: "\n".join(display.lines(row)) for i, row in reports(source).items()}


def test_replay_withdrawal_and_repair():
    normal = panel("replay/aligned55.jsonl", replay=True)
    repaired = panel("replay/repair55_dds.jsonl", replay=True)
    assert "回放 · 无控制" in normal[35] and "实录位移" in normal[35]
    assert "计划首动作  右转" in normal[35] and "运动基元 + Hybrid A*" in normal[35]
    assert "本帧撤销 1 条边" in normal[36] and "无路径  Hybrid A* 达上限" in normal[36]
    assert "计划首动作" not in normal[36] and "上步实测" not in normal[36]
    assert "规划长度  2.34 m" in repaired[36] and "本帧撤销 1 条边" in repaired[36]
    assert "本帧撤销 2 条边" in repaired[37]
    assert "规划长度  1.72 m" in normal[37] and "规划长度  1.72 m" in repaired[37]


def test_probe_is_not_a_driven_path():
    text = panel(PROBE)
    assert "仅方向探测段" in text[719] and "直距 1.97 m" in text[719]
    assert "计划首动作  左转" in text[719] and "上步实测  右转 5.94°" in text[719]
    assert "上步实测  左转 6.88°" in text[720] and "余段重验通过" in text[720]
    assert "仅绕行观察段" in text[721] and "上步实测  左转 6.88°" in text[721]
    assert "撤销" not in text[721] and "方向探测" not in text[721]
    assert "上步实测  倒车 6.00 cm" in text[724] and "仅绕行观察段" in text[724]
    assert "无可用观察段" in text[946] and "达上限 ×9" in text[946]
    assert "上步实测  静止" in text[946] and "终姿已确认" not in text[946]


def test_orbit_view_does_not_imply_3d_planning():
    source = "garage/main_entry_20261219_011246/navigation.jsonl"
    report = reports(source)[91]
    text = panel(source, garage=True)[91]
    assert report["at_final_goal"] and report["execution"] == "tracking"
    assert "终姿已确认" in text and "9.1 s" in text
    assert "上步实测  前进 4.00 cm" in text and "里程轨迹 XYZ   ·   规划投影 XY" in text
    assert "计划首动作" not in text


def test_exploration_can_rotate_at_zero_xy_distance():
    text = panel("sim/indoor_explorelongrvizcmu01/audit.jsonl")[389]
    assert "自主探索" in text and "探索目标" in text and "直距 0.00 m" in text
    assert "上步实测  左转" in text and "终姿已确认" not in text


def test_measured_tiny_pivots_do_not_read_as_zero():
    rows = reports("garage/grade10_down_probe_01/navigation.jsonl")
    turn = measured_change(rows[169], rows[170], False)
    assert "右转" in turn and "1.15e-06 rad" in turn and "0.00°" not in turn
    assert "左转" in measured_change(rows[170], rows[171], False)


def test_same_stamp_replanning_and_missing_poses():
    rows = reports(PROBE)
    display = MissionDisplay()
    assert "等待连续位姿" in display.lines(rows[719])[-1]
    first = display.lines(rows[720])
    assert first == display.lines(rows[720])
    assert "等待连续位姿" in display.lines(rows[723])[-1]
    assert "等待连续位姿" in display.lines(rows[719])[-1]
    assert measured_change(rows[719], rows[721], False) is None
    assert measured_change(rows[719], dict(rows[720], stamp_ns=rows[721]["stamp_ns"]), False) is None
    assert measured_change(rows[719], dict(rows[720], measured_pose=None), False) is None


def test_first_moving_global_span_only():
    rows = reports(PROBE)
    stamp = rows[719]["stamp_ns"]
    with (ROOT / PROBE).open() as log:
        e = next(e for e in map(json.loads, log)
                 if e["topic"] == "global_path" and e["stamp_ns"] == stamp)
    assert e["poses"] == 2
    a = (*e["start"][:2], e["start_yaw"])
    b = (*e["end"][:2], e["end_yaw"])
    hdr = Header(frame_id=e["frame"])
    hdr.stamp.sec, hdr.stamp.nanosec = divmod(stamp, 10**9)
    route = path(hdr, [a, b], e["end"][2])
    ring, arrow = selected_leg(route).markers
    assert ring.header == arrow.header == hdr and ring.action == arrow.action == Marker.ADD
    assert len(arrow.points) == 3
    assert all(math.dist((p.x, p.y), b[:2]) == pytest.approx(.155) for p in ring.points)
    assert arrow.points[1].x == pytest.approx(a[0] + .62 * (b[0]-a[0]))
    assert arrow.points[1].y == pytest.approx(a[1] + .62 * (b[1]-a[1]))


def test_clear_previous_waypoint_after_stop_or_pivot():
    hdr = Header(frame_id="map")
    pivot = [(0., 0., 0.), (0., 0., .5)]
    for msg in (Route(header=hdr), path(hdr, pivot, 1.)):
        cleared = selected_leg(msg).markers
        assert {m.ns for m in cleared} == {"next_waypoint", "route_bearing"}
        assert all(m.action == Marker.DELETE and not m.points for m in cleared)
    short = path(hdr, [*pivot, (.2, 0., 0.), (1., 0., 0.)], 1.)
    ring, arrow = selected_leg(short).markers
    assert ring.action == Marker.ADD and arrow.action == Marker.DELETE
    assert ring.points[0].x == pytest.approx(.2+.155)
