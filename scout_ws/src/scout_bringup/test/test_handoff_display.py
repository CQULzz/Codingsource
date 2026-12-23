"""Switch the panel without presenting a partial route as a return."""
from scout_bringup.mission_display import MeasuredHistory, MissionDisplay


def test_mission_time_and_target_remain_distinct():
    view, history = MissionDisplay(), MeasuredHistory()
    first = dict(stamp_ns=500_000_000, version=1, goal_type="hub", measured_m2=1.,
                 status="planned", ok=True, word="R", handoff=dict(
                     phase="exploration", start_ns=500_000_000, return_after_ns=1_000_000_000))
    text = " ".join(view.lines(first))
    assert "距计划返航  1.0 s" in text
    history.update(first)
    denied = dict(stamp_ns=1_500_000_000, version=11, measured_m2=4., ok=False,
                  status="goal_hard_obstacle", handoff=dict(phase="return_home", switch_version=11))
    text = " ".join(view.lines(denied))
    assert "任务返航" in text and "目标包络被硬障碍否决" in text and "终姿已确认" not in text
    history.update(denied)
    assert len(history.samples) == 2
    manual = dict(denied, stamp_ns=1_600_000_000, version=12, handoff=dict(phase="manual"))
    text = " ".join(view.lines(manual))
    assert "人工导航" in text and "任务返航" not in text


def test_relay_annotation_does_not_imply_a_dispatched_tail():
    view = MissionDisplay()
    record = dict(stamp_ns=47_500_000_000, version=475, decision_version=475,
                  status="verified", ok=True, word="-", goal_type="relay",
                  relay=dict(ticks=150, left_ticks=186, local_gain=0, whole_gain=41),
                  relay_measured_since_dispatch=0, exploration_choice=dict(policy="rate_path_ticks"))
    text = " ".join(view.lines(record))
    assert "中继首段 150 拍" in text and "余段 186 拍未发" in text and "选单站" not in text
    assert "预测新增  本段 0 格  ·  全程 41 格" in text and "实测新增  0 格" in text


def test_home_and_goal_differ_and_reset_on_new_task():
    from test_vehicle_display import sample, shapes
    from scout_bringup.vehicle_display import VehicleView
    import math
    import pytest
    from visualization_msgs.msg import Marker
    od, row = sample(111)
    state = dict(home=(.17,-.22,math.pi/2), home_z=.33, phase="exploration", start_ns=100_000_000,
                 return_after_ns=20_000_000_000, initial_measured_m2=4.2,
                 gained_measured_m2=100.1, active_prior_only_cells=32)
    info = dict(row, handoff=state)
    view = VehicleView(False)
    view.observe(od)
    body, goal = view.decide(info)
    home = shapes(body)
    points = home["mission_home"].points
    assert home["mission_home"].action == home["initial_heading"].action == Marker.ADD
    assert (sum(p.x for p in points[:4])/4,sum(p.y for p in points[:4])/4) == pytest.approx((.17,-.22))
    assert points[0].z == pytest.approx(.79) and home["initial_heading"].points[1].y == pytest.approx(.66)
    assert goal.markers[0].points[0].x == pytest.approx(row["target"][0])
    text = " ".join(MissionDisplay().lines(info))
    assert all(q in text for q in ("紫菱形","金箭头","首帧实测 4.20","累计新增 100.10","仅靠先验 32 格","最近执行回执"))
    assert shapes(view.decide(row)[0])["mission_home"].action == Marker.DELETE
