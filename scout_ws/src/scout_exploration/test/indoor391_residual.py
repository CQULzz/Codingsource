"""At each actual TARE group transition, retest the previous Path on the current map.

This check never calls a planner or publishes controls. A counterfactual ends
at its first different control. Later transitions use their own actual inputs.
"""
from collections import Counter
from math import cos, dist, sin
from pathlib import Path
from types import SimpleNamespace
from zipfile import ZipFile
import json
import sys

WS=Path(__file__).resolve().parents[3]
STUDY=WS/"evidence/exploration/tunnel120_study"
BUILD=STUDY/"build_frozen"
RUN=Path("/mnt/data/scout_research_20261219/sim77/tare39_01")
sys.path[:0]=[str(BUILD/"src"/name) for name in ("scout_navigation","scout_exploration","scout_exploration/test")]
from scout_navigation.engine import Engine, Mission, check_motion, quantize, swept_cells, support_counts
from scout_navigation.messages import decode_grid
from grid_map_msgs.msg import GridMap
from rclpy.serialization import deserialize_message
from tunnel_compare import terminal, sealed, lines, read, sha, check
from tunnel_observations import HT, ODOM, TICK, same_pose, payload, check_odom
from tunnel_wire import first_motion, read_path, PATH
from indoor391_compare import N, PROTOCOL


def bound():
    recipe=read(STUDY/"tare_indoor.json")
    check(sha(STUDY/"tare_indoor.json")=="0b89bbbc1532b0d9ced5185b33db4f1c6016d172c2ce026adf5b05f55f934ae7"
          and recipe["protocol"]==PROTOCOL and read(RUN/"build.json")==dict(recipe["checked"],
          frame_budget=N,parent_frame_budget=1201,policy="tare",adapter_manifest=recipe["tare"]),"wrong study")
    signed={key:d for d,key in (line.split(None,1) for line in (STUDY/"sources.sha256").read_text().splitlines())}
    check(sha(STUDY/"sources.sha256")==recipe["checked"]["sources_manifest_sha256"],"source manifest")
    for key,d in signed.items():
        if key.startswith(("src/scout_navigation/","src/scout_exploration/test/")):
            check(sha(BUILD/key)==d,"changed frozen source "+key)
    check(Path(sys.modules["scout_navigation.engine"].__file__).is_relative_to(BUILD),"mixed engine")
    fb=RUN/"feedback"
    track=list(lines(fb/"trajectory.jsonl"))
    term=terminal(fb,track,N)
    closure=sealed(fb,term)
    seal=read(fb/"seal.json")
    nav=[q["source_status"] for q in track[1:]]+[term["source_status"]]
    check(read(RUN/"native_check.json")["stage"]=="closed" and read(RUN/"sweep.json")["ok"]
          and read(RUN/"result.json")["terminal_verified"],"trial not complete")
    for name,d in seal["files"].items():
        check(sha(RUN/name)==d,"changed raw file")
    p=RUN/"bridge/evidence/tare"/RUN.name/"decisions.jsonl"
    check(sha(p)==seal["chain"]["sha256"][str(p)],"altered decisions")
    plans=list(lines(p))
    check(len(plans)==N and all(x==r["navigation"] for x,r in zip(nav,plans)),"navigation disagreement")
    path_index={e["stamp_ns"]:e for e in read(RUN/"wire.json")["messages"] if e["topic"]==PATH}
    with ZipFile(RUN/"wire.zip") as z:
        for v,r in enumerate(plans,1):
            route=read_path(payload(z,path_index[v*TICK]),v*TICK)
            check(len(r["path"])==len(route)==nav[v-1]["path_poses"] and
                  all(same_pose(p,q) for p,q in zip(r["path"],route)),"different Path")
    return track,plans,nav,dict(closure=closure,files=seal["files"],decisions_sha256=sha(p))


def predicted(m,pose,points):
    """Stop at the first translation. This is frozen geometry, without synthetic observations."""
    index=1
    cmds=[]
    for k in range(1,152):
        index,d,w=first_motion(pose,points,index)
        status,key,margin=check_motion(m.layer,(*pose[:3],0),(d,w))
        cmds.append(dict(command=[d,w],check=status,key=key,margin=margin))
        if d or not w:
            return dict(first=cmds[0]["command"],trace=cmds,tick_to_translation=k if d else None,
                        every_substep_passes=all(q["check"]=="ok" for q in cmds))
        pose=(*pose[:2],pose[2]+w)
    raise ValueError("uncapped pivot")


def prev_path(m,old,current):
    x,p=old["navigation"],current["navigation"]
    e=SimpleNamespace(mission=m,mode="navigation",sim_prior=True,measured=tuple(p["measured_pose"]),
                      path=[tuple(q) for q in old["path"]],word=x["word"],goal=tuple(x["requested_goal"]),
                      target=tuple(x["target"]),prefix_source=x["prefix_source"])
    check(e.goal==e.target and x["ok"] and x["intermediate"] and len(e.path)==len(e.word)+1,
          "unexpected source target")
    conflict=Engine._goal_blocked(e)
    keep=Engine._remaining(e)
    if keep is None:
        return dict(residual_valid=False,old_goal_hard=conflict)
    points,word,nprior=keep
    keys=set()
    cells=swept_cells(points,word,keys)
    status,key,margin=m.layer.gates(sorted(keys))
    support=support_counts(m,cells,"")
    check(status=="ok" and not support["unsupported_cells"] and not support["hard_cells"],"bad retained proof")
    return dict(residual_valid=True,old_goal_hard=conflict,word=word,endpoint=points[-1],
                prior_checks=nprior,gate_count=len(keys),gate_margin=margin,**support,
                **predicted(m,e.measured,points))


def compute():
    track,plans,nav,binding=bound()
    frames=read(RUN/"rejection_cdr.json")["frames"]
    m=None
    rows=[]
    checks=0
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        for v,(q,x,r) in enumerate(zip(track,nav,plans),1):
            pair=frames[str(v*TICK)]
            check(all(pair[name]["sha256"]==r["cdr_sha256"][name] for name in (HT,ODOM)),
                  "consumed different measurement")
            check_odom(payload(z,pair[ODOM]),v*TICK,q)
            p=decode_grid(deserialize_message(payload(z,pair[HT]),GridMap))
            pose=x["measured_pose"]
            check(same_pose(pose,q["odom_xyyaw"]) and v==x["version"] and p["ns"]==v*TICK,"pose or clock")
            root=(*quantize(pose[:3]),pose[3])
            if m is None:
                m=Mission("scout",root,sim_prior=True,start_xy=(0.,0.))
            m.ingest_ht(p,task=m.task,parent=m.version,root=root)
            check((len(m.direct),len(m.veto),len(m.scores),len(m.measured_seen))==
                  (x["direct"],x["veto"],x["scored"],x["measured_cells"]),"different terrain history")
            if v<=5:
                continue
            old=plans[v-2]
            if x["tare"]["state"]=="held":
                # The controller's observed continuations are controls for this test.
                e=prev_path(m,old,r)
                check(e["residual_valid"] and e["old_goal_hard"] is None and x["revalidated"]
                      and e["word"]==x["word"] and same_pose(e["endpoint"],x["planned_end"])
                      and e["gate_count"]==x["directional_gates"] and e["support_cells"]==x["swept_support_cells"]
                      and abs(x["gate_margin"]-e["gate_margin"])<1.e-8 and
                      (v==N or dist(e["first"],[track[v]["signed_m"],track[v]["turn_rad"]])<1.e-8),
                      "replay mismatch at held version "+str(v))
                checks+=1
                continue
            check(v%5==0 and x["tare"]["state"]=="new" and v<N and q["state"]=="tracking",
                  "unexpected group boundary")
            e=prev_path(m,old,r)
            actual=predicted(m,pose,r["path"])
            check(dist(actual["first"],[track[v]["signed_m"],track[v]["turn_rad"]])<1.e-8,
                  "predicted actual first motion mismatch")
            different=(dist(e["first"],actual["first"])>1.e-8) if e["residual_valid"] else None
            rows.append(dict(version=v,pose=pose,previous_source=old["tare"]["source_frame"],
                previous_target=old["navigation"]["lattice_goal"],new_target=x["lattice_goal"],
                old=e,selected_end=x["planned_end"],selected=actual,different_first=different))
    def summarize(seq):
        return dict(groups=len(seq),residual_valid=sum(r["old"]["residual_valid"] for r in seq),
            hard_goal=sum(r["old"]["old_goal_hard"] is not None for r in seq),
            old_substeps_pass=sum(bool(r["old"].get("every_substep_passes")) for r in seq),
            first_command_changed=sum(r["different_first"] is True for r in seq),
            old_translation_ticks=dict(Counter(r["old"].get("tick_to_translation") for r in seq)),
            new_translation_ticks=dict(Counter(r["selected"].get("tick_to_translation") for r in seq)),
            first_change=next((r["version"] for r in seq if r["different_first"]),None))
    return dict(scope="Only one map per test. No future terrain, switching rollover, simulated sensing or actuation.",
                binding=binding,versions=v,held_checks=checks,all_changes=summarize(rows),
                pivot_from_230=summarize([r for r in rows if r["version"]>=230]),
                alternating_from_235=summarize([r for r in rows if r["version"]>=235]),boundaries=rows)


if __name__=="__main__":
    print(json.dumps(compute(),allow_nan=False,indent=2))
