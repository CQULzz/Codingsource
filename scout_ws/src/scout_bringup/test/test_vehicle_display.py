"""Read-only visualization checks. Captured Tunnel and October messages where available."""
import json
import math
from pathlib import Path

import pytest
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from scout_bringup.mission_display import MissionDisplay
from scout_bringup.vehicle_display import VehicleView, measured, clearance

BASE = Path("/mnt/data/scout_research_20261219")
TUNNEL = BASE / "tunnel_main_01/wire"
OCTOBER = BASE / "october_view_default_01/cdr"


def sample(v, root=TUNNEL, manual=False):
    f = f"{v:04}" if root == TUNNEL else f"{v:03}"
    if not root.exists():
        pytest.skip("Original release archive is not mounted")
    raw = (root / (f+"_odom.cdr")).read_bytes()
    odom = deserialize_message(raw, Odometry)
    suffix = "_manual" if manual else ""
    msg = (root / (f+"_navigation_status"+suffix+".cdr")).read_bytes()
    return odom, json.loads(deserialize_message(msg, String).data)


def shapes(markers):
    checked = deserialize_message(serialize_message(markers), MarkerArray)
    return {m.ns:m for m in checked.markers}


def test_main_wire_every_decision_centred_measured_and_no_previous_direction_on_turn():
    view = VehicleView(False)
    first_outside = None
    old = None
    reverse = pivot = still = 0
    for v in range(1,237):
        od, row = sample(v)
        initial = deserialize_message(serialize_message(od), Odometry)
        if v % 2:
            assert view.observe(od) is None
            body, goal = view.decide(row)
        else:
            clear, no_goal = view.decide(row)
            assert clear.markers[0].action == Marker.DELETEALL
            assert no_goal.markers[0].action == Marker.DELETE
            body, goal = view.observe(od)
        m = shapes(body)
        assert all(mark.header==od.header for mark in m.values())
        # CDR alignment bytes are unspecified. Compare every decoded field.
        assert od == initial
        assert deserialize_message(serialize_message(od), Odometry) == initial
        assert all(mark.action==Marker.ADD for mark in (m['heading'],m['hull'],m['simulation_prior']))
        assert all(abs(math.hypot(p.x,p.y)-3.) < 1e-8 for p in m['simulation_prior'].points)
        x,y,a,_ = measured(od)
        assert math.dist((x,y,a),row['measured_pose'][:3]) < 1e-7
        box = [(p.x,p.y) for p in m['hull'].points]
        assert len(box)==5 and box[0]==box[4]
        assert math.dist(box[0],box[1])==pytest.approx(.93)
        assert math.dist(box[1],box[2])==pytest.approx(.70)
        assert math.dist((x,y),tuple(sum(t)/4 for t in zip(*box[:4]))) < 1e-8
        if clearance((x,y,a))>1e-7 and first_outside is None:first_outside=v
        tip=m['heading'].points[1]
        assert (tip.x-x,tip.y-y)==pytest.approx((.465*math.cos(a),.465*math.sin(a)))
        arrow=m['last_translation']
        moving=old and math.dist(old[:2],(x,y))>1e-7
        if moving:
            assert arrow.action==Marker.ADD
            a0,b,a1=arrow.points
            dx,dy=x-old[0],y-old[1]
            vec=(b.x-.5*(a0.x+a1.x), b.y-.5*(a0.y+a1.y))
            assert vec[0]*dx+vec[1]*dy>0 and abs(vec[0]*dy-vec[1]*dx)<1e-7
            reverse += dx*math.cos(a)+dy*math.sin(a)<0.
        else:
            assert arrow.action==m['last_translation_edge'].action==Marker.DELETE
            if old and abs(old[2]-a)>1e-7:pivot += 1
            elif old:still += 1
        old=(x,y,a)
    assert first_outside==111 and reverse and pivot and still


def test_goal_delete_held_manual_and_reverse_time():
    view = VehicleView(True)
    display = MissionDisplay(True)
    old,prev=sample(21,OCTOBER)
    od,row=sample(22,OCTOBER)
    _,manual=sample(22,OCTOBER,True)
    view.observe(old); view.decide(prev); view.observe(od)
    frame,goal=view.decide(row)
    assert shapes(frame)['simulation_prior'].action==Marker.DELETE
    assert goal.markers[0].points[0].x==pytest.approx(.96)
    # Exercise the display protocol using the captured old and new coordinates.
    switched=dict(manual,auto_selection=dict(event='reselected',old_goal=row['target'],new_goal=manual['target']))
    text=' '.join(display.lines(switched))
    assert '新目标' in text and '旧目标' in text and '同帧改选' in text
    body,g=view.decide(switched)
    assert body==frame and g.markers[0].points[0].x==pytest.approx(.52)
    released=dict(switched, ok=False, target=None, requested_goal=None,
                  auto_selection=dict(event='released',old_goal=manual['target'],new_goal=None))
    assert view.decide(released)[1].markers[0].action==Marker.DELETE
    assert '自动解锁' in ' '.join(display.lines(released))
    manual=dict(manual,auto_selection=dict(event='manual',enabled=False))
    assert '人工目标' in ' '.join(display.lines(manual))
    assert '人工目标' in ' '.join(display.lines(dict(manual,auto_selection=None)))
    assert '人工目标' not in ' '.join(display.lines(prev))
    assert shapes(view.decide(prev)[0])['last_translation'].action==Marker.DELETE
    assert '上步位移方向' not in ' '.join(MissionDisplay(False,True).lines(row))


def test_scene_config_keeps_goal_input_but_has_no_latched_pose_display():
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'rviz/scout.rviz').read_text())
    view=cfg['Visualization Manager']
    topics={m.get('Topic',{}).get('Value') for m in view['Displays'] if m['Enabled']}
    assert {'/scout/current_goal','/scout/measured_vehicle'} <= topics and '/scout/goal' not in topics
    assert any(t['Class'].endswith('SetGoal') for t in view['Tools'])


def test_display_timestamp_holes_and_restart():
    d=VehicleView(False)
    for v in (111,113,111):
        od,row=sample(v)
        d.observe(od)
        body,_=d.decide(row)
        assert shapes(body)['last_translation'].action==Marker.DELETE
