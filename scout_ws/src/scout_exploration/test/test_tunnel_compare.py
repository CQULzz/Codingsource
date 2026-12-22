"""Only archived observations and commands; no forged score layer or end receipt."""
import sys
from io import BytesIO
from pathlib import Path
import json
import subprocess
import tarfile
import pytest

from tunnel_compare import (lines, observer, review, verify_steps, prefix, compare, selection,
                            PRIMARY, OBSERVATIONS, TICK)
from tunnel_study import ROOT, freeze, identity, inspect, ORDER, SYSTEM, command

HISTORICAL=ROOT/"evidence/sim/path_ticks.AQnGQM55"
TOOLS=ROOT/"evidence/sim/tunnel_120_capture"
pytestmark=pytest.mark.skipif(not HISTORICAL.is_dir(),reason="requires original archived decisions")


def archive(name):
    track=list(lines(HISTORICAL/name/"feedback/trajectory.jsonl"))
    return track,[r["source_status"] for r in track[1:]]


@pytest.mark.parametrize("name",PRIMARY)
def test_earlier_receipt_cannot_become_full_trial(name):
    r=review(HISTORICAL/name,name,{})["report"]
    assert not r["primary_eligible"] and r["metrics"]["integral_m2_s"] is None
    assert r["metrics"]["prefix_frames"]==r["issued_intervals"]==389
    assert r["metrics"]["prefix_integral_m2_s"]==2641.30464
    assert r["observer"]["matched"]+len(r["observer"]["missing_versions"])==389
    assert "terminal:" in r["problems"][0]


def test_legacy_forged_order_and_extra_control_are_rejected():
    track,nav=archive(PRIMARY[0])
    nav[0]["exploration_choice"]["route_audit"]["menu"]["first"].reverse()
    with pytest.raises(ValueError):
        selection(nav[0],PRIMARY[0])
    track,nav=archive(PRIMARY[0])
    track[1]["signed_m"]=-track[1]["signed_m"]
    with pytest.raises(ValueError):
        verify_steps(track,nav,PRIMARY[0])


def test_partial_last_line_and_observer(tmp_path):
    f=tmp_path/"audit.jsonl"
    original=HISTORICAL/PRIMARY[0]/f.name
    b=next(x for x in original.open("rb") if json.loads(x)["topic"]=="navigation_status")
    x=json.loads(b)["result"]
    f.write_bytes(b+b[:15])
    issues=[]
    assert len(prefix(f,issues))==1 and issues
    f.write_bytes(b+b)
    with pytest.raises(ValueError):
        observer(f,[x])
    f.write_bytes(b)
    assert observer(f,[x,None])["missing_versions"]==[2]
    f.write_bytes(b'{"topic":"goal_pose"}\n')
    with pytest.raises(ValueError):
        observer(f,[x])


def test_same_historical_words_not_a_new_trial_comparison():
    a,b=(review(HISTORICAL/p,p,{}) for p in PRIMARY[:2])
    result=compare(a,b)
    assert result["first_dispatch_fork"] is None and result["first_changed_control_source"] is None
    assert not result["common_input"]


@pytest.mark.skipif(not (TOOLS/"stage.py").exists(),reason="workspace-only packaging rehearsal")
def test_ephemeral_archive_and_staged_verifier(tmp_path):
    study=tmp_path/"temporary_package"
    # The capture hooks were reviewed against a particular planner source.
    # Exercise the full packaging and tamper checks on that Git tree, and
    # separately ensure that those hooks still reject an unreviewed planner.
    ref="e02d034a8ebeba1418e193d57a8fade798ea6d51"
    original=tmp_path/"original"
    data=subprocess.check_output(["git","archive",ref,"src"],cwd=ROOT)
    with tarfile.open(fileobj=BytesIO(data)) as t:
        assert all((x.isfile() or x.isdir()) and (original/x.name).resolve().is_relative_to(original)
                   for x in t.getmembers())
        t.extractall(original)
    planner="src/scout_navigation/scout_navigation/node.py"
    if (ROOT/planner).read_bytes()!=(original/planner).read_bytes():
        with pytest.raises(ValueError,match="review the planner source"):
            inspect(ROOT,TOOLS)
    proof=freeze(study,original,TOOLS)
    assert proof["ready_for_packaging"] and tuple(proof["protocol"]["order"])==ORDER
    assert OBSERVATIONS==1201 and SYSTEM not in PRIMARY and proof["protocol"]["tick_ns"]==TICK
    assert all("policy:="+p in command(p,tmp_path/p) for p in ORDER)
    build=study/"build_frozen"
    with tarfile.open(study/"src.tar.gz") as t:
        for item in t.getmembers():
            assert item.isfile() and (build/item.name).resolve().is_relative_to(build)
        t.extractall(build)
    args=[sys.executable,"-B",str(build/"src/scout_exploration/test/tunnel_study.py"),"verify",str(study)]
    assert json.loads(subprocess.check_output(args))==identity(study)
    for rel,h in proof["base"].items():
        from compare_closed_loop import sha
        assert sha(original/rel)==h and sha(build/rel)!=h
    path=build/"src/scout_exploration/scout_exploration/study_record.py"
    path.write_bytes(path.read_bytes()+b"\n")
    assert subprocess.run(args,capture_output=True).returncode!=0
