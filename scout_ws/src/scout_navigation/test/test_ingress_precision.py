"""Controller-scale ingress tests on an original registered Garage HT crop.

Only local motion gates are queried. These unit tests do not recreate a mission
history, later observations, a roadmap decision or a physical deployment.
"""
from hashlib import sha256
import gzip
import json
from math import dist,pi
from pathlib import Path

import pytest

from scout_navigation.engine import ingress, egress, check_motion, swept_cells
from scout_navigation.motion import advance, angle
from scout_navigation.terrain import Mission,world

RUN=Path(__file__).resolve().parents[3]/"evidence/garage/grade10_down_probe_01"


@pytest.fixture(scope="module")
def crop():
    if not (RUN/"ht_14500000000.cdr.gz").exists():
        pytest.skip("needs original Garage HT 145")
    GridMap=pytest.importorskip("grid_map_msgs.msg").GridMap
    from rclpy.serialization import deserialize_message
    from scout_navigation.messages import decode_grid
    data=gzip.decompress((RUN/"ht_14500000000.cdr.gz").read_bytes())
    rows=list(map(json.loads,(RUN/"navigation.jsonl").read_text().splitlines()))
    h=next(q for q in rows if q["topic"]=="ht" and q["stamp_ns"]==14500000000)
    assert sha256(data).hexdigest()==h["ht_sha256"]
    packet=decode_grid(deserialize_message(data,GridMap))
    assert int(packet["ns"])==h["stamp_ns"]
    m=Mission("local-gate", (0,144,4,1))
    m.ingest_ht(packet,task=m.task,parent=0,root=m.root)
    recorded=next(q["result"]["measured_pose"] for q in rows
                  if q["topic"]=="navigation_status" and q["result"]["version"]==169)
    return m.layer,tuple(recorded)


def checked(layer,p):
    b,error=ingress(layer,p)
    assert not error and b["points"][0]==p
    q=p
    for action,next_pose in zip(b["actions"],b["points"][1:]):
        assert check_motion(layer,q,action)[0]=="ok"
        q=advance(q,action)
        assert q==next_pose
    target=world(b["root"])
    assert dist(q[:2],target[:2])<1.e-10 and abs(angle(q[2]-target[2]))<1.e-10
    assert q[3]==b["root"][3]
    return b


def test_measured_residual_starts_with_a_real_forward_step(crop):
    layer,p=crop
    b=checked(layer,p)
    assert b["word"]=="F" and b["root"]==(0,169,4,1)
    assert b["actions"][0][0]==pytest.approx(.039999999627435834,abs=1.e-14)
    cells=swept_cells([q[:3] for q in b["points"]],b["word"])
    assert all(x in layer.support and x not in layer.m.veto for x in cells)


@pytest.mark.parametrize("gear",[-1,0,1])
def test_exact_pose_preserves_gear(crop,gear):
    p=(*world((0,168,4)),gear)
    b=checked(crop[0],p)
    assert b["word"]=="" and b["root"]==(0,168,4,gear)


@pytest.mark.parametrize("yaw",[-.012,.012])
def test_real_pivot_stays_at_the_measured_centre(crop,yaw):
    p=(0.,6.72,pi/2+yaw,-1)
    b=checked(crop[0],p)
    assert b["word"]==("-" if yaw>0 else "+")
    assert b["root"]==(0,168,4,-1) and b["points"][-1][:2]==p[:2]


@pytest.mark.parametrize("offset,word,gear",[(.004,"R",-1),(-.004,"F",1)])
def test_keep_millimetre_motion_and_its_gear(crop,offset,word,gear):
    p=(0.,6.72+offset,pi/2,-gear)
    b=checked(crop[0],p)
    assert b["word"]==word and b["root"]==(0,168,4,gear)
    assert b["actions"][0][0]==pytest.approx(-offset)


def test_close_user_goal_still_uses_the_exact_terminal_connector(crop):
    start=world((0,168,4))
    target=(0.,6.722,pi/2+.01)
    points,word,reason=egress(crop[0],start,target)
    assert reason is None and word=="F+"
    assert points[-1]==pytest.approx(target,abs=1.e-10)
    assert dist(start[:2],points[0][:2])==pytest.approx(.002)


def test_no_valid_unmeasured_step_beyond_crop(crop):
    layer,_=crop
    p=(0.,10.56,pi/2,1)
    assert check_motion(layer,p,(.04,0.))[0]!="ok"
    b,why=ingress(layer,p)
    assert b is None and why[0]!="ok"


@pytest.mark.parametrize("gear",[-1,0,1])
@pytest.mark.parametrize("delta",[-.12,.12])
def test_roundoff_at_same_centre_is_a_measured_pivot(crop,gear,delta):
    # Pair87 v70/71 exposed this branch during a pivot. Perturb the centre
    # of the real Garage crop by a rounding residue in both dimensions.
    p=(4.3e-16,6.72+1.e-14,pi/2+delta,gear)
    b=checked(crop[0],p)
    assert b["word"]==("-" if delta>0 else "+")
    assert b["root"]==(0,168,4,gear)
    assert b["points"][-1][:2]==p[:2]
    assert len(b["actions"])==1 and b["actions"][0][0]==0.
    assert b["actions"][0][1]==pytest.approx(-delta,abs=1.e-14)
