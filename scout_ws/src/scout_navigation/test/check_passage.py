"""Audit a recorded +y aperture using only HT up to a named decision.

The bounds come from a separate scene evaluation. They select test columns
after ingestion and never enter the mission, planner, scoring or control.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import ceil, dist, floor
from pathlib import Path

from diagnose_prefix import GridMap, Odometry, decode_grid, events, xytheta, zipped
from scout_navigation import lattice as T
from scout_navigation.engine import quantize, ingress
from scout_navigation.motion import angle, template
from scout_navigation.roadmap import Roadmap
from scout_navigation.terrain import Mission
from terminal_audit import terminal


def supply(m, packet, cells):
    """Partition support failures instead of returning only the first one."""
    missing = sorted(q for q in cells if q not in m.layer.support)
    groups, examples = Counter(), {}
    i0,j0 = (round(a/T.S)+120 for a in packet["xy"][:2])
    for q in missing:
        i,j = i0-q[0],j0-q[1]
        inside = 0 <= i < 241 and 0 <= j < 241
        if q in m.hard:
            cause = "hard"
        elif q in m.veto:
            cause = "temporary_veto"
        elif not inside:
            cause = "outside_latest_crop"
        elif q in m.expired:
            cause = "expired"
        elif packet["ph"][i,j]:
            cause = "height_without_measurement"
        else:
            cause = "missing_height"
        groups[cause] += 1
        if groups[cause] <= 4:
            examples.setdefault(cause,[]).append(q)
    return dict(required=len(cells),unsupported=len(missing),causes=groups,examples=examples)


def gates(m,readers):
    reasons, examples = Counter(), {}
    margin = 1.
    for reader in sorted(readers):
        reason,key,gap = m.layer.gates([reader])
        if reason=="ok":
            margin = min(gap,margin)
            continue
        reasons[reason] += 1
        if reasons[reason]<=4:
            examples.setdefault(reason,[]).append(key)
    return dict(count=len(readers),denied=sum(reasons.values()),causes=reasons,examples=examples,
                passing_margin=margin if sum(reasons.values())<len(readers) else None)


def column(m,packet,x,h,y0,y1):
    cmd = "F" if h==4 else "R"
    start = (x,y0,h,0)
    proof = m.layer.replay(start,cmd*(y1-y0),audit=True)
    cells,readers = set(),set()
    for y in range(y0,y1+1):
        _,ks,body = template(h,cmd if y<y1 else "S")
        cells.update((x+i,y+j) for i,j in body)
        readers.update((x+i,y+j,k,z) for i,j,k,z in ks)
    support = supply(m,packet,cells)
    scores = gates(m,readers)
    assert proof["ok"] == (not support["unsupported"] and not scores["denied"])
    return dict(x=x,world_x=x*T.S,h=h,cmd=cmd,proof=proof,support=support,directions=scores)


def audit(folder,bounds,version=None):
    rows = events(folder)
    focus = (next(r for r in rows if r["version"]==version) if version is not None
             else next((r for r in rows if not r["ok"]),rows[-1]))
    path = folder/"rejection_cdr.zip"
    h = sha256()
    with path.open("rb") as source:
        for block in iter(lambda:source.read(1048576), b""):
            h.update(block)
    manifest = json.loads((folder/"rejection_cdr.json").read_text())
    assert h.hexdigest()==manifest["sha256"]
    changes=[]
    last_count=None
    # Reconstruct the complete evidence history without recomputing searches.
    for i,pair in enumerate(zipped(path),1):
        row = rows[i-1]
        pose = xytheta(pair[Odometry].pose.pose)
        packet = decode_grid(pair[GridMap])
        assert i==row["version"] and int(packet["ns"])==i*100000000==row["stamp_ns"]
        assert dist(pose[:2],row["measured_pose"][:2])<1.e-7
        assert abs(angle(pose[2]-row["measured_pose"][2]))<1.e-7
        root = (*quantize(pose),row["measured_pose"][3])
        if i==1:
            m = Mission("door-check",root,sim_prior=True,start_xy=(0.,0.))
        m.ingest_ht(packet,task=m.task,parent=m.version,root=root)
        assert (len(m.seen),len(m.direct),len(m.veto),len(m.scores),len(m.measured_seen)) == tuple(
            row[k] for k in ("observed_cells","direct","veto","scored","measured_cells"))
        if row["passage_sites"]!=last_count:
            last_count=row["passage_sites"]
            changes.append(dict(version=i,sites=last_count,pose=pose))
        if i==focus["version"]:
            break
    assert i==focus["version"]
    bridge,why = ingress(m.layer,(*pose,root[3]))
    if bridge:
        m.root = bridge["root"]
    assert list(m.root)==focus["grid_root"]
    graph = Roadmap(m)
    assert len(graph.sites)==focus["sites"] and len(graph.throats)==focus["passage_sites"]
    goal = quantize(focus["requested_goal"])
    stop = {(goal[0]+a,goal[1]+b) for a,b in template(goal[2],"S")[2]}
    report = dict(run=folder.name,sha256=h.hexdigest(),through_version=i,
                  row={k:focus[k] for k in ("status","at_final_goal","measured_pose","grid_root",
                    "requested_goal","remaining_goal_m","intermediate_target","why","terminal_reason",
                    "prefix_trials","stats","changes")},ingress=why,
                  stop=supply(m,packet,stop),stop_gate=m.layer.why(goal,"S"),
                  current_actions={c:m.layer.check(m.root,c) for c in T.CMDS},
                  grid_goal=goal,passage_count_changes=changes)
    if m.layer.ok(goal):
        report["terminal"] = terminal(m.layer,m.root[:3],goal,cap=100)
    left,right,entry,exit_y = bounds
    assert right-left > 2*T.B and entry < exit_y
    # Start with the front short of the entrance, finish with the rear past the exit.
    y0,y1 = floor((entry-T.A)/T.S),ceil((exit_y+T.A)/T.S)
    xs = range(ceil((left+T.B)/T.S),floor((right-T.B)/T.S)+1)
    columns = [column(m,packet,x,h,y0,y1) for x in xs for h in (4,12)]
    report.update(evaluator_only_aperture_m=bounds,centre_rows=(y0,y1),
                  centred_columns=columns,straight_passes=sum(c["proof"]["ok"] for c in columns),
                  nearby_sites=[dict(xy=xy,headings=heads,throat=xy in graph.throats)
                     for xy,heads,_ in graph.sites.values()
                     if left-.6 <= xy[0]*T.S <= right+.6 and entry-1.6 <= xy[1]*T.S <= exit_y+1.6],
                  scope="current HT only; axis-aligned column probes do not rule out angled trajectories")
    return report


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    p.add_argument("--version",type=int)
    p.add_argument("--bounds",nargs=4,type=float,metavar=("LEFT","RIGHT","ENTRY_Y","EXIT_Y"))
    a=p.parse_args()
    if not a.bounds:
        scene=json.loads((a.folder/"passage.json").read_text())
        a.bounds=[*scene["entry_x_m"],scene["entry_y_m"],scene["exit_y_m"]]
    print(json.dumps(audit(a.folder,a.bounds,a.version),allow_nan=False,indent=2))
