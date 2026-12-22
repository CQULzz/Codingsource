"""Small configuration and coordinate regressions. No ROS nodes or synthetic HT."""
from math import dist, pi
import json
import pytest

from scout_navigation.engine import Engine
from scout_navigation.observation import AXIS_X, axis, history, shifts
from scout_navigation import lattice as T
from scanner_contract import archive_calibration


@pytest.mark.parametrize("override", [
    {"scanner_profile":""}, {"scanner_profile":"other"},
    {"sim_prior":False}, {"mode":"exploration"}, {"goal":"auto"}, {"goal":""},
])
def test_requires_calibrated_navigation(override):
    args=dict(goal="1,2,0",sim_prior=True,prefix_profile="sensor",scanner_profile="aede_planar_helios")
    with pytest.raises(ValueError,match="planar AEDE"):
        Engine(**dict(args,**override))


def test_defaults_and_explicit_sensor():
    default=Engine()
    assert (default.prefix_profile,default.search_profile,default.update_profile)==("progress","baseline","full")
    for profile in ("progress","detour","probe"):
        e=Engine("1,2,0",sim_prior=True,prefix_profile=profile)
        assert not hasattr(e,"scanner_profile")
    e=Engine("1,2,0",sim_prior=True,prefix_profile="sensor",scanner_profile="aede_planar_helios")
    assert e.observation_attempts==set() and e.scanner_profile=="aede_planar_helios"


@pytest.mark.parametrize("kind,scene,goal",[
    ("replay","indoor","1,2,0"), ("exploration","tunnel","1,2,0"),
    ("navigation","garage","1,2,0"), ("navigation","indoor","auto"),
])
def test_foreign_archives_rejected(tmp_path,kind,scene,goal):
    args=["ros2","launch","scout_bringup",kind+".launch.py","scene:="+scene,"goal:="+goal]
    (tmp_path/"cmd.json").write_text(json.dumps(args))
    with pytest.raises(ValueError,match="planar AEDE"):
        archive_calibration(tmp_path)


def test_measured_motion_and_wrap():
    assert axis((1.,2.,0.))==pytest.approx((1.+AXIS_X,2.))
    assert axis((1.,2.,pi/2))==pytest.approx((1.,2.+AXIS_X))
    poses=[(0.,0.,pi-.05),(0.,0.,-pi+.05),(.059,0.,-pi+.05)]
    points=list(history(poses))
    assert len(points)==5 and points[-1]==pytest.approx(axis(poses[-1]))
    assert all(dist(a,b)<=.0200000001 for a,b in zip(points,points[1:]))


def test_parallel_shifts_preserve_gear_and_reverse_goal():
    start=(2,-3,12,-1)
    target=(1,6,12)
    words=list(shifts(start,target))
    assert words
    for price,word in words:
        u=start
        total=0
        for cmd in word:
            total+=T.ns(u[2],cmd)
            u=T.next_state(u,cmd)
        assert u[:3]==target and total==price<=3000000000
        for cmd in T.invert(word):
            u=T.next_state(u,cmd)
        assert u[:3]==start[:3]
