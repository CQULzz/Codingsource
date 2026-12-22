"""Run the real adapter callbacks on measured history through the first control fork.

No DDS, actuation, invented observations, or joins from after a changed action.
Use a separate process per staged mode to keep Python module identities distinct.
"""
from argparse import ArgumentParser
from copy import deepcopy
from pathlib import Path
import json
from math import dist
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import sys
from zipfile import ZipFile

from tare_stage import MODES, ROOT, BUILD, TEST, stage
from tunnel_observations import payload, check_odom, HT, ODOM, TICK
from tunnel_compare import lines, read, sha, check
from tunnel_wire import first_motion
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from scout_navigation.messages import decode_grid
from scout_navigation.engine import Engine

RUN=Path("/mnt/data/scout_research_20261219/sim77/tare39_01")
NATIVE=RUN/"bridge/evidence/tare"/RUN.name


def main(mode,src):
    spec=read(src/"source.json")
    check(spec["mode"]==mode and all(sha(src/"experiments/tare"/k)==h for k,h in spec["tare"]["adapters"].items()),
          "adapter drift")
    sys.path.insert(0,str(src/"experiments/tare"))
    import sim_bridge, sim_live_check, sim_planner
    import rclpy.utilities
    check(rclpy.utilities.g_default_context is None,"node context present")
    check(Path(sys.modules[Engine.__module__].__file__).resolve().is_relative_to(BUILD/"install"),
          "requires the checked shared installation")
    receipt=read(RUN/"feedback/seal.json")
    for name in ("decisions.jsonl","receipts.jsonl","native.jsonl"):
        p=NATIVE/name
        check(sha(p)==receipt["chain"]["sha256"][str(p)],"unsealed native log")
    check(sha(RUN/"rejection_cdr.json")==receipt["files"]["rejection_cdr.json"]
          and sha(RUN/"feedback/trajectory.jsonl")==receipt["trajectory_sha256"],"changed index")
    frames=read(RUN/"rejection_cdr.json")["frames"]
    joins=[q for q in lines(NATIVE/"receipts.jsonl") if q["kind"]=="join"]
    plans=list(lines(NATIVE/"decisions.jsonl"))
    track=list(lines(RUN/"feedback/trajectory.jsonl"))
    # Native output is taken from the archived receipt, not regenerated.
    class LiveProposals:
        def submit(self,_cloud,_odom,previous):
            p=deepcopy(plans[len(steps)]["tare"])
            old=p["previous_feedback"]
            check((previous is None)==(old is None) and
                  (not previous or all(previous[k]==v for k,v in old.items())),"feedback diverged")
            if p["goal"] is not None:
                p["goal"]=tuple(p["goal"])
            p["previous_feedback"]=deepcopy(previous)
            return p
    steps=[]
    engine=sim_bridge.make_engine(LiveProposals(),mode)
    end=10
    changed=[]
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        for v in range(1,end+1):
            previous=plans[v-1]
            orig=previous["navigation"]
            pair=frames[str(v*TICK)]
            check(all(pair[k]["sha256"]==previous["cdr_sha256"][k] for k in (HT,ODOM)),"input mismatch")
            check_odom(payload(z,pair[ODOM]),v*TICK,track[v-1])
            ht=decode_grid(deserialize_message(payload(z,pair[HT]),GridMap))
            if v>1:
                ack=joins[v-1]["consumed_readback"]
                check(sim_planner.physical_feedback(ack,engine.previous_feedback,"indoor")
                      and engine.execution_feedback(ack),"unmatched real execution")
            engine.prepare(None,None)
            measured=orig["measured_pose"]
            engine.ingest(ht,measured[:3],gear=measured[3])
            row=engine.plan()
            engine.issued_ns,engine.issued_version=v*TICK,v
            actual=track[v]
            moved=first_motion(measured,engine.path,1)[1:] if row["ok"] else (0.,0.)
            steps.append(json.loads(json.dumps(dict(path=engine.path,navigation=row,tare=row["tare"]),allow_nan=False)))
            if dist(moved,(actual["signed_m"],actual["turn_rad"]))>1e-7:
                changed.append(v)
                break
            check(row["word"]==orig["word"] and row["ok"]==orig["ok"] and
                  steps[-1]["path"]==previous["path"],"unexpected change before fork")
    check(changed==([10] if mode=="same_lattice" else []),"unexpected first control")
    # This subroutine checks the 9 acknowledged intervals only, no terminal claim.
    summary=sim_live_check.verify_handoffs(steps,track[:len(steps)],mode)
    bad=deepcopy(steps)
    bad[-1]["navigation"]["handoff"]["permit_source"]=5
    try:
        sim_live_check.verify_handoffs(bad,track[:len(steps)],mode)
    except ValueError:
        pass
    else:
        raise ValueError("misattributed source accepted")
    check(rclpy.utilities.g_default_context is None,"unexpected ROS initialization")
    return dict(mode=mode,confirmed_intervals=summary["intervals"],inspected_observations=len(steps),
                original_prefix_ends_before=changed or None,proposed_last_tick=moved,checker=summary,
                observation_source="original CDR HT and odometry, archived native TARE proposals",
                published=False,post_fork_feedback_used=False,adapter_files=spec["tare"]["adapters"])


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    cli.add_argument("mode",choices=MODES)
    cli.add_argument("--source",type=Path)
    a=cli.parse_args()
    if a.source:
        row=main(a.mode,a.source)
    else:
        with TemporaryDirectory(prefix="tare_offline_test_") as t:
            folder=Path(t)/"source"
            stage(a.mode,folder)
            row=main(a.mode,folder)
    print(json.dumps(row,indent=2,allow_nan=False))
