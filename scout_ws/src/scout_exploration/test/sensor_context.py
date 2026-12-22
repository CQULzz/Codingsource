"""Read-only reconstruction of the second Indoor sensor probe. No node or model.

Run from scout_ws with single-threaded BLAS and nice -n 15 python3 -B.
Each forecast sees only the current HT and the observation history up to it.
"""
from collections import Counter
from math import dist
from pathlib import Path
import json
from zipfile import ZipFile

import numpy as np
from scipy.ndimage import distance_transform_edt

from context_holdout import (ROOT, S, DEPTH, LIMIT, RADIUS, CORE, RAYS, box, grid,
                             admit, frontier, storage)
from tunnel_observations import (HT, ODOM, TICK, check_odom, check_trajectory, digest,
                                 index_frames, payload, require, unique)
from scout_navigation.observation import AXIS_X, BEAM_RADIUS, address

RUN = Path("/mnt/data/scout_research_20261219/sim77/indoor_door_sensor01")
CAPTURE = "36eb6d2fb82d43a531f7a307e2d42062c9945e068035cf7f8a855bead7615946"
BEGIN, END, READER, NEW = 721, 783, (31,360,6), (45,418)
HALF = 25
DISK = [(i,j) for i in range(-6,7) for j in range(-6,7) if (i*i+j*j)*S**2 <= RADIUS**2]
MASKS = ("me","fresh","ob","hard","expired","source","v")


def load(name):
    return json.loads((RUN/name).read_bytes(),object_pairs_hook=unique)


def bind():
    history = load("history.json")
    hashes = history["sha256"]
    index = load("rejection_cdr.json")
    frames,names,count = index_frames(index,END+1)
    require(count==END==history["continuous_pairs"] and history["entities"]==END+1 and
            history["unpaired"]=={str((END+1)*TICK):[ODOM]} and history["all_reports_replayable"]
            and index["sha256"]==hashes["rejection_cdr.zip"]==CAPTURE, "wrong capture or horizon")
    for name,h in hashes.items():
        require(digest(RUN/name)==h, "changed input "+name)
    require(set(("terrain_profile:=flat","variance_profile:=cmu","prefix_profile:=sensor",
                 "scene:=indoor"))<=set(load("cmd.json")), "wrong sensor trial")
    refs = load("sources.json")
    source = {}
    for pkg,keys in (("scout_navigation",("storage","observation","explore")),
                     ("scout_perception",("gpu","upstream","messages"))):
        for key in keys:
            rel = f"src/{pkg}/{pkg}/{key}.py"
            source[rel] = digest(ROOT/rel)
            require(source[rel]==refs[rel],"different reference "+rel)
    def rows(name):
        with (RUN/name).open() as stream:
            return [json.loads(r,object_pairs_hook=unique) for r in stream]
    track = rows("trajectory.jsonl")
    nav = rows("receipts.jsonl")
    require(len(nav)==END and len(track)==END+1,"truncated run")
    check_trajectory(track)
    for v,r in enumerate(nav,1):
        require(r==dict(topic="navigation_status",result=track[v]["source_status"]) and
                track[v]["source_plan_ns"]==v*TICK, "source receipt disagreement")
    x = nav[BEGIN-1]["result"]
    proof = x["probe_proof"]
    axis = address(x["intermediate_target"])
    require(proof["version"]==BEGIN and tuple(proof["missing_reader"])==READER and
            proof["predicted_first_unknown"]==[list(NEW)] and x["prefix_source"]=="sensor_probe" and
            axis==tuple(round(a/S) for a in proof["axis_xy"]), "wrong probe")
    return frames,names,track,axis,dict(inputs=hashes,source=source)


def xy(mask,corner):
    return {(corner[0]-i,corner[1]-j) for i,j in np.argwhere(mask).tolist()}


def snapshot(p,far,focus):
    """Return world-coordinate sets. Do not extend or pad a clipped observation."""
    x,y = focus[:2]
    a,b = p["corner"]
    i,j = a-x,b-y
    require(min(i,j,240-i,240-j)>=DEPTH,"incomplete context halo")
    def window(k):
        return np.s_[i-k:i+k+1,j-k:j+k+1]
    roi = window(DEPTH)
    c = x+DEPTH,y+DEPTH
    bits = {k:xy(p[k][roi],c) for k in ("source","me","ob","hard","expired","fresh")}
    bits["far"] = xy(far[window(HALF)],(x+HALF,y+HALF))
    bits["expired_in_window"] = xy(p["expired"][window(HALF)],(x+HALF,y+HALF))
    scores = p["s"][:,i,j]
    flags = {k:bool(p[k][i,j]) for k in MASKS}
    valid = len(bits["far"])<=LIMIT and not bits["expired_in_window"]
    require(flags["v"]==valid and bool(np.isfinite(scores).all())==(valid and flags["me"]),
            "invalid context reconstruction")
    row = dict(**flags, scores=[float(v) if np.isfinite(v) else None for v in scores],
               halo_sources=len(bits["source"]),window_sources=int(p["source"][window(HALF)].sum()),
               halo_fresh=len(bits["fresh"]),window_fresh=int(p["fresh"][window(HALF)].sum()),
               far=len(bits["far"]),deficit=max(0,len(bits["far"])-LIMIT),
               window_expired=len(bits["expired_in_window"]))
    return row,bits


def footprint(points):
    return {(x+i,y+j) for x,y in points for i,j in DISK}


def contribution(sites,missing):
    """Optimistic increase in near coverage, with all previous sources retained."""
    return missing & footprint(sites)


def diff(prev,curr,v):
    event = dict(v=v)
    for key in ("source","me","ob","hard","expired","expired_in_window","far"):
        for suffix,delta in (("add",curr[key]-prev[key]),("drop",prev[key]-curr[key])):
            if delta:
                event[key+"_"+suffix] = sorted(delta)
    gained = prev["far"]-curr["far"]
    lost = curr["far"]-prev["far"]
    added = curr["source"]-prev["source"]
    removed = prev["source"]-curr["source"]
    require(gained==contribution(added,prev["far"]) and lost==contribution(removed,curr["far"]),
            "source change cannot explain changed near sites")
    if added:
        event.update(added_fresh=sorted(added & curr["fresh"]),
                     witnesses=[dict(xy=q,near=sorted(contribution([q],gained)))
                                for q in sorted(added) if contribution([q],gained)])
    return event if len(event)>1 else None


def line(origin,goal,veto):
    """Exact centre-to-centre planar supercover, including both sides of a tie."""
    x,y = origin
    dx,dy = goal[0]-x,goal[1]-y
    u,w = (1 if dx>0 else -1),(1 if dy>0 else -1)
    dx,dy = abs(dx),abs(dy)
    i=j=0
    while i<dx or j<dy:
        a,b = (2*i+1)*dy,(2*j+1)*dx
        if a==b:
            blockers = [q for q in ((x+u,y),(x,y+w)) if q in veto]
            if blockers:
                return blockers[0]
        if a<=b:
            x,i=x+u,i+1
        if a>=b:
            y,j=y+w,j+1
        if (x,y) in veto:
            return x,y
    return None


def view(m,origin,missing,useful,details=False):
    """No-return and veto are distinct. No free-space or physical visibility claims."""
    x,y = origin
    first = frontier(m,origin)
    pre_veto = set()
    hits = []
    for k,ray in enumerate(RAYS):
        blocker = None
        for group in ray:
            pts = [(x+i,y+j) for i,j in group]
            if blocker is None:
                blocker = next((q for q in pts if q in m.veto),None)
            if NEW in pts:
                hits.append(dict(ray=k,veto=blocker))
            if blocker is None:
                pre_veto.update(pts)
    require(first<=pre_veto,"frontier through a veto")
    broad = pre_veto & useful
    result = dict(axis=origin,first_count=len(first),first_useful=sorted(first & useful),
                  first_reduction=len(contribution(first,missing)),broad_useful=len(broad),
                  broad_reduction=len(contribution(broad,missing)),new_first=NEW in first,
                  new_in_sampled_fan=hits,new_center_distance_m=dist(origin,NEW)*S,
                  new_center_veto=line(origin,NEW,m.veto),reader_center_veto=line(origin,READER[:2],m.veto))
    if details:
        result.update(first=sorted(first),broad_sites=sorted(broad))
    return result,first


def sight(m,origin,missing,useful):
    bars = Counter()
    visible = set()
    for q in useful:
        barrier = line(origin,q,m.veto)
        if barrier is None:
            visible.add(q)
        else:
            bars[barrier]+=1
    require(len(visible)+sum(bars.values())==len(useful),"occlusion count")
    return dict(axis=origin,all_in_range=max(dist(origin,q) for q in useful)<=60,
                clear_centres=len(visible),clear_reduction=len(contribution(visible,missing)),
                blocked=sum(bars.values()),first_hard=sum(n for q,n in bars.items() if q in m.hard),
                first_veto=[dict(xy=q,count=n,hard=q in m.hard) for q,n in sorted(bars.items())])


def partition(initial,changes,rows):
    """Post-hoc certificate for this archive only. No navigation or model assumption beyond 2D."""
    # Closed grid squares. The vertical strip separates all left sites. The L-shaped strip
    # separates all upper-right sites, even for angles between two sampled rays.
    def rect(x0,x1,y0,y1):
        return {(x,y) for x in range(x0,x1+1) for y in range(y0,y1+1)}
    hard = rect(16,16,329,391) | rect(43,43,370,391) | rect(43,62,370,370)
    left,right = rect(6,9,335,385),rect(50,56,377,385)
    require(not changes and set(map(tuple,initial["hard"]))==hard and
            set(map(tuple,initial["far"]))==left|right,"spatial partition not stable")
    l,r = footprint(left),footprint(right)
    require(l<=rect(0,15,329,391) and r<=rect(44,62,371,391),"unexpected useful sites")
    # The calibrated offset plus the complete beam-origin ring bounds all yaws.
    margin = (abs(AXIS_X)+BEAM_RADIUS)/S
    extent = [[min(a)/S-margin,max(a)/S+margin] for a in zip(*(q["pose"][:2] for q in rows))]
    (xmin,xmax),(ymin,ymax)=extent
    require(16.5<xmin<=xmax<42.5 and 328.5<ymin<=ymax<391.5,"origin outside separator")
    return dict(left_far=len(left),upper_right_far=len(right),left_possible_sources=len(l),
                upper_right_possible_sources=len(r),stable_hard_cells=len(hard),axis_and_ring_box_cells=extent,
                bound_m=AXIS_X+BEAM_RADIUS,
                assumption="2D hard squares in the 63x63 halo are opaque. No conclusion on 3D returns.")


def audit():
    frames,names,track,end_axis,provenance = bind()
    tiles,rows,changes,initial,ever_fresh = {},[],{"reader":[],"new":[]},{},{}
    previous,first_measured = {},{}
    direct_start = None
    views,prior_view,new_measured = [],{},[]
    prior_h = {}
    changed_h = {"reader":Counter(),"new":Counter()}
    with ZipFile(RUN/"rejection_cdr.zip") as z:
        require(len(z.namelist())==len(names) and set(z.namelist())==names,"zip membership")
        for v in range(1,END+1):
            pair = frames[v]
            check_odom(payload(z,pair[ODOM]),v*TICK,track[v-1])
            p = grid(payload(z,pair[HT]),v*TICK)
            nav = track[v]["source_status"]
            require(not (p["fresh"] & ~p["me"]).any() and not (p["hard"] & ~p["ob"]).any(),
                    "inconsistent direct and risk channels")
            m = admit(tiles,p,nav)
            m.hard = storage.Cells(tiles,"hard")
            for name,q in (("reader",READER[:2]),("new",NEW)):
                if q in m.measured_seen:
                    first_measured.setdefault(name,v)
            if v<BEGIN:
                continue
            if v==BEGIN:
                direct_start = set(m.measured_seen)
                previous_measured = direct_start
            elif len(m.measured_seen)!=len(previous_measured):
                now = set(m.measured_seen)
                require(not previous_measured-now,"lost historical ground")
                new_measured.append(dict(v=v,added=sorted(now-previous_measured)))
                previous_measured = now
            far = distance_transform_edt(~p["source"])*S>RADIUS
            require(np.array_equal((box(far)<=LIMIT)&(box(p["expired"])==0),p["v"][CORE]),
                    "published valid mask does not match context")
            origin = address(track[v-1]["odom_xyyaw"])
            row = dict(v=v,axis=origin,measured=len(m.measured_seen),pose=track[v-1]["odom_xyyaw"])
            for name,q in (("reader",READER),("new",NEW)):
                row[name],state = snapshot(p,far,q)
                x,y = q[:2]
                a,b = p["corner"]
                h = p["h"][a-x-DEPTH:a-x+DEPTH+1,b-y-DEPTH:b-y+DEPTH+1]
                if name in prior_h:
                    old = prior_h[name]
                    changed = xy(np.isfinite(h)&np.isfinite(old)&(h!=old),(x+DEPTH,y+DEPTH))
                    changed_h[name].update(changed)
                    row[name]["finite_height_changed"] = len(changed)
                prior_h[name]=h.copy()
                if v==BEGIN:
                    initial[name]={k:sorted(s) for k,s in state.items() if k!="fresh"}
                    ever_fresh[name]=set()
                else:
                    change = diff(previous[name],state,v)
                    if change:
                        changes[name].append(change)
                ever_fresh[name].update(state["fresh"])
                previous[name]=state
            missing = previous["reader"]["far"]
            useful = footprint(missing)
            require(not useful & previous["reader"]["source"],"covered far cells")
            row["useful"] = len(useful)
            row["new_only_reduction"] = len(contribution([NEW],missing))
            row["view"],here = view(m,origin,missing,useful,v==BEGIN)
            if v==BEGIN:
                target,there = view(m,end_axis,missing,useful,True)
                require(there-here=={NEW}, "did not reproduce the declared gain")
                weights = Counter((x+i,y+j) for x,y in missing for i,j in DISK)
                need = row["reader"]["deficit"]
                first_view = dict(parked=row["view"],proposed=target,novel=sorted(there-here),
                    far=sorted(missing),useful=sorted(useful),overlap_hist=sorted(Counter(weights.values()).items()),
                    sufficient_single_sources=sorted(q for q,n in weights.items() if n>=need),
                    nearest_new_to_window_m=max(0,NEW[1]-READER[1]-HALF)*S,
                    nearest_new_to_far_m=min(dist(NEW,q) for q in missing)*S,
                    new_in_own_window_reduction=len(contribution([NEW],previous["new"]["far"])),
                    end_sight=sight(m,end_axis,missing,useful))
            # Visibility depends only on axis, local veto and far masks. Cache repeated views.
            sig = origin,frozenset(m.veto),frozenset(m.hard),frozenset(missing)
            if sig not in prior_view:
                prior_view[sig] = len(views)
                views.append(sight(m,origin,missing,useful))
            row["sight"] = prior_view[sig]
            rows.append(row)
    summary = {}
    for name in ("reader","new"):
        at = [q[name] for q in rows]
        summary[name]=dict(first_measured=first_measured.get(name),
            fresh=[r["v"] for r in rows if r[name]["fresh"]],
            scored=[r["v"] for r in rows if r[name]["scores"][6] is not None],
            far_range=[min(r["far"] for r in at),max(r["far"] for r in at)],
            expiry_frames=[r["v"] for r in rows if r[name]["window_expired"]],
            source_additions=sum(len(e.get("source_add",[])) for e in changes[name]),
            source_losses=sum(len(e.get("source_drop",[])) for e in changes[name]),
            far_removed=sum(len(e.get("far_drop",[])) for e in changes[name]),
            far_added=sum(len(e.get("far_add",[])) for e in changes[name]),
            finite_height_changes=[[x,y,n] for (x,y),n in sorted(changed_h[name].items())],
            ever_fresh_in_halo=sorted(ever_fresh[name]))
    region = partition(initial["reader"],changes["reader"],rows)
    return dict(run=RUN.name,verified_history=[1,END],analyzed=[BEGIN,END],entity_without_ht=END+1,
        provenance=provenance,reader=READER,predicted_unknown=NEW,
        model=dict(cell_m=S,window=51,halo=63,near_radius_m=RADIUS,max_far=LIMIT,validity_checks=len(rows)*179**2,
                   visibility="96 supercover rays to 60 cells at rounded planar scanner axis. "
                   "Broad allows unknown until veto. Centre lines test every useful site independently. "
                   "Both use persistent 2D navigation veto, not physical ray tracing. "
                   "Source additions are optimistic geometry only, never motion approval or measured area."),
        decision=first_view,summary=summary,measured_added=sorted(set(m.measured_seen)-direct_start),
        measured_events=new_measured,planar_partition=region,
        initial=initial,changes=changes,sight=views,rows=rows)


if __name__=="__main__":
    print(json.dumps(audit(),separators=(",",":"),allow_nan=False))
