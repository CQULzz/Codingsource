"""First-deviation tests on actual maps, without stepping simulation or making future observations."""
from dataclasses import replace
from types import SimpleNamespace
from math import dist
import json
from pathlib import Path
import sys
from zipfile import ZipFile

from tare_handoff import Prefix, handoff, make_engine, MODES
from indoor391_residual import (WS, RUN, STUDY, BUILD, Mission, quantize, HT, ODOM, TICK,
    decode_grid, GridMap, deserialize_message, payload, check_odom, first_motion, check, lines, sha, read)
sys.path.insert(0, str(RUN/"bridge/experiments/tare"))
from sim_bridge import TareEngine

OUT = WS/"evidence/exploration/tunnel120"
ARCHIVE = RUN/"bridge/evidence/tare"/RUN.name


def check_group(version, plans, track, residual):
    first = version-5
    old = plans[first-1]
    prefix = Prefix.start(first,old["tare"],quantize(old["tare"]["goal"]),old["path"])
    moved = any(abs(q["signed_m"])>1e-7 for q in track[first:version])
    prefix = replace(prefix,translated=moved)
    p = plans[version-1]["tare"]
    choices = {m:handoff(m,prefix,p,quantize(p["goal"]),tracking=True,
               old_blocked=residual["old"]["old_goal_hard"] is not None) for m in MODES}
    return prefix,choices


def transfer(mode, mission, plans, track, joins, v, prefix, ref):
    """No alternative planner call is permitted. Only check an already issued suffix."""
    x,y = plans[v-2],plans[v-1]
    past,new = x["navigation"],y["navigation"]
    p = dict(y["tare"],goal=tuple(y["tare"]["goal"]))
    def submit(_cloud,_odom,receipt):
        check(receipt==y["tare"]["previous_feedback"],"mismatched physical feedback")
        return p
    e = make_engine(SimpleNamespace(submit=submit),mode)
    check(isinstance(e,TareEngine),"different base engine")
    e.mission = mission
    # Summary fields are historical logging only. No graph query or replan may occur.
    e.graph = SimpleNamespace(edges={},local_checks=None,summary=lambda:dict(version=v))
    e.choose = lambda: (_ for _ in ()).throw(ValueError("unexpected replan"))
    e.issued_version,e.issued_ns = v-1,(v-1)*TICK
    e.previous_feedback = dict(y["tare"]["previous_feedback"],execution=None)
    e.measured = tuple(past["measured_pose"])
    e.goal=e.target=tuple(past["requested_goal"])
    e.hubs,e.word,e.path = [],past["word"],[tuple(q) for q in x["path"]]
    e.intermediate,e.prefix_source = tuple(past["intermediate_target"]),past["prefix_source"]
    e.prefix=replace(prefix,translated=any(q["signed_m"] for q in track[prefix.issued:v-1]))
    e.untraversed_cells,e.gear_source = new["untraversed_cells"],new["gear_source"]
    from scout_navigation.motion import advance
    _,e.expected_ds,w=first_motion(e.measured,e.path,1)
    e.expected_pose=advance(e.measured,(e.expected_ds,w))[:3]
    check(e.execution_feedback(joins[v-1]["consumed_readback"]),"missing bound readback")
    e.prepare(None,None)
    e.measured=tuple(new["measured_pose"])
    e.trajectory=[tuple(past["measured_pose"][:3]),tuple(new["measured_pose"][:3])]
    row=e.plan()
    hint=row["handoff"]
    _,d,w=first_motion(e.measured,e.path,1)
    r=ref["old"]
    check(row["revalidated"] and hint["transferred"] and hint["permit_source"]==v
          and hint["motion_source"]==prefix.source and row["word"]==r["word"]
          and row["directional_gates"]==r["gate_count"] and row["swept_support_cells"]==r["support_cells"]
          and abs(row["gate_margin"]-r["gate_margin"])<1e-8 and dist((d,w),r["first"])<1e-8
          and dist((d,w),ref["selected"]["first"])>1e-8,"different transfer result")
    return dict(version=v,handoff=hint,old_lease_expired=prefix.through<v,
        current_goal=row["requested_goal"],retained_end=row["planned_end"],
        transferred_tick=[d,w],actual_tick=ref["selected"]["first"],gates=row["directional_gates"],
        swept_cells=row["swept_support_cells"],margin=row["gate_margin"],current_map_only=True)


def main():
    reference=OUT/"indoor391_residual.json"
    check(sha(reference)=="2da1789459aaf239465fa9d8d1ef323866ea9d9cfc99d53f6d4159f0d217bf32","changed reference")
    previous=read(reference)
    seal=read(RUN/"feedback/seal.json")
    check(sha(RUN/"feedback/trajectory.jsonl")==seal["trajectory_sha256"] and
          sha(RUN/"rejection_cdr.json")==seal["files"]["rejection_cdr.json"] and
          all(sha(ARCHIVE/name)==seal["chain"]["sha256"][str(ARCHIVE/name)]
              for name in ("receipts.jsonl","decisions.jsonl")),"unbound source")
    check(sha(RUN/"bridge/experiments/tare/sim_bridge.py")==
          read(STUDY/"tare_indoor.json")["tare"]["adapters"]["sim_bridge.py"],"bridge drift")
    track=list(lines(RUN/"feedback/trajectory.jsonl"))
    plans=list(lines(ARCHIVE/"decisions.jsonl"))
    joins=[r for r in lines(ARCHIVE/"receipts.jsonl") if r["kind"]=="join"]
    picked={}
    counts={k:[] for k in MODES}
    for r in previous["boundaries"]:
        v=r["version"]
        prefix,rules=check_group(v,plans,track,r)
        for mode,rule in rules.items():
            if rule in ("same_lattice","first_translation") and r["old"]["residual_valid"]:
                counts[mode].append(v)
                if r["different_first"] and mode not in picked:
                    picked[mode]=(v,prefix,r)
    check({m:t[0] for m,t in picked.items()}=={"same_lattice":10,"first_translation":235},"wrong fork")
    frames=read(RUN/"rejection_cdr.json")["frames"]
    m=None
    forks={}
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        for v in range(1,max(t[0] for t in picked.values())+1):
            pair=frames[str(v*TICK)]
            x=plans[v-1]
            check(all(pair[k]["sha256"]==x["cdr_sha256"][k] for k in (HT,ODOM)),"different map")
            check_odom(payload(z,pair[ODOM]),v*TICK,track[v-1])
            packet=decode_grid(deserialize_message(payload(z,pair[HT]),GridMap))
            pose=x["navigation"]["measured_pose"]
            root=(*quantize(pose[:3]),pose[3])
            if m is None:
                m=Mission("scout",root,sim_prior=True,start_xy=(0.,0.))
            m.ingest_ht(packet,task=m.task,parent=m.version,root=root)
            check(m.version==v and m.ns==v*TICK and len(m.measured_seen)==x["navigation"]["measured_cells"],
                  "different history")
            for mode,(index,prefix,r) in picked.items():
                if v==index:
                    forks[mode]=transfer(mode,m,plans,track,joins,v,prefix,r)
    return dict(scope="One dispatch on each original history at first disagreement, no post-fork observation.",
        reference_sha256=sha(reference),engine_sha256=sha(Path(__file__).with_name("tare_handoff.py")),
        conditional_transfer_opportunities=counts,first_different_issued_controls=forks)


if __name__=="__main__":
    print(json.dumps(main(),allow_nan=False,indent=2))
