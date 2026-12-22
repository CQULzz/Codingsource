"""One-frame context recovery on independent recorded trajectories.

Do not rank, choose or replan routes. Only the current map and current
published Path can enter forecast(). Future sources are attribution labels.
Pure CPU. Run from scout_ws with BLAS threads set to one.
"""
from collections import Counter, defaultdict
from contextlib import closing
from hashlib import sha256
import json
from math import cos, sin
from pathlib import Path
import sqlite3
from types import SimpleNamespace
import sys
from zipfile import ZipFile

import numpy as np
from scipy.ndimage import distance_transform_edt

from tunnel_observations import CDR, TICK, HT, ODOM, check_odom, digest, payload, require, same_pose
from tunnel_wire import NAV, PATH, first_motion, read_path, text_message

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/"src/scout_navigation"))
from scout_navigation.explore import _rays, frontier
from scout_navigation.motion import geometry, yawbin
from scout_navigation import storage
from scout_navigation.lattice import OFF
from scout_navigation.prior import inside as prior_inside

SIM = ROOT/"evidence/sim"
RUNS = ("pair87_capture/frozen87", "tunnel_explorewirecmu01", "indoor_farwirecmu01")
S, RADIUS, LIMIT, DEPTH = .04, .25, 260, 31
CORE = np.s_[31:-31,31:-31]
NAMES = ("h","ph","me","v","ob","hard","fresh","expired",*(f"s{k}" for k in range(8)))
RAYS = _rays(60,96)


def grid(raw, t):
    c = CDR(raw, t)
    res, lx, ly, x, y, z, qx, qy, qz, qw = (c.number("d") for _ in range(10))
    require((res,lx,ly,qx,qy,qz,qw)==(S,241*S,241*S,0,0,0,1) and
            all(abs(v/S-round(v/S)) < 1.e-5 for v in (x,y)), "HT geometry")
    keys = tuple(c.string() for _ in range(c.number("I")))
    require(keys == NAMES and c.number("I")==1 and c.string()=="h" and c.number("I")==16, "HT fields")
    a = {}
    for name in keys:
        dims = [(c.string(),c.number("I"),c.number("I")) for _ in range(c.number("I"))]
        require(dims == [("column_index",241,241**2),("row_index",241,241)] and
                c.number("I")==0 and c.number("I")==241**2, "HT strides")
        arr = np.frombuffer(c.take(4*241**2),dtype="<f4").reshape(241,241).T
        if name in NAMES[1:8]:
            require(np.all((arr==0)|(arr==1)), "nonbinary mask")
            arr = arr.astype(bool)
        a[name] = arr
    require(c.number("H")==c.number("H")==0 and c.at==len(c.data), "HT trailer")
    a["s"] = np.stack([a.pop(f"s{k}") for k in range(8)])
    a["corner"] = round(x/S)+120, round(y/S)+120
    a["source"] = a["me"] | (a["ob"] & np.isfinite(a["h"]))
    require(np.array_equal(a["me"], a["ph"]) and not (a["me"] & a["ob"]).any()
            and np.array_equal(np.isfinite(a["h"]) & ~a["source"], a["expired"])
            and np.array_equal(np.isfinite(a["s"]),np.broadcast_to(a["me"] & a["v"],a["s"].shape)),
            "context or wire support mismatch")
    return a


def records(path, nav, info):
    """One pair at a time, in header order. A sparse sqlite id index contains no predicted quantities."""
    if (path/"observations.zip").exists():
        archive = path/"observations.zip"
        index = json.loads((path/"observations.json").read_bytes())
        info["observations_sha256"] = digest(archive)
        require(index["sha256"]==info["observations_sha256"] and index["count"]==len(nav), "bad HT archive")
        with ZipFile(archive) as z:
            for v in range(1,len(nav)+1):
                row = index["frames"][str(v*TICK)]
                yield payload(z,row[HT]),payload(z,row[ODOM]),None
        return
    dbpath = path/"observations/observations_0.db3"
    with closing(sqlite3.connect(dbpath.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)) as db:
        slots = defaultdict(dict)
        for topic,key,head in db.execute("""SELECT t.name,m.id,CASE WHEN t.name=? THEN m.data ELSE substr(m.data,1,20) END
                FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name IN (?,?,?,?) ORDER BY m.id""",
                (NAV,NAV,PATH,HT,ODOM)):
            if topic == NAV:
                event = text_message(head)[0]
                t = event["stamp_ns"]
                require(event == nav[t//TICK-1],"NAV differs from audit")
            else:
                t = int.from_bytes(head[4:8],"little")*10**9+int.from_bytes(head[8:12],"little")
            require(t>0 and t%TICK==0 and topic not in slots[t], "CDR time/duplicate")
            slots[t][topic] = key
        info["unpaired_tail"] = {str(t//TICK): sorted(x) for t,x in slots.items() if t>len(nav)*TICK}
        def get(k):
            return db.execute("SELECT data FROM messages WHERE id=?", (k,)).fetchone()[0]
        for v in range(1,len(nav)+1):
            row = slots[v*TICK]
            require(set(row)=={NAV,HT,ODOM,PATH}, "partial map or path")
            yield get(row[HT]),get(row[ODOM]),get(row[PATH])


def box(mask, half=25):
    """Integer counts at 179² candidate centers, including an outer near-source margin."""
    t = np.pad(mask,((1,0),(1,0))).cumsum(0,dtype=np.int32).cumsum(1,dtype=np.int32)
    w = 2*half+1
    b = t[w:,w:]-t[:-w,w:]-t[w:,:-w]+t[:-w,:-w]
    margin = DEPTH-half
    return b[margin:-margin,margin:-margin] if margin else b


def far(src):
    return box(distance_transform_edt(~src)*S > RADIUS)


def admit(tiles,p,nav):
    """Use the same persistent veto, current support and never-seen masks as the navigator."""
    storage.update(tiles,*p["corner"],p["me"],p["ob"],p["hard"],p["fresh"],p["me"]&p["v"],p["s"])
    m = SimpleNamespace(**{name:storage.Cells(tiles,name) for name in ("veto","direct","seen","measured_seen")})
    require([len(m.veto),len(m.direct),len(m.measured_seen)] ==
            [nav["veto"],nav["direct"],nav["measured_cells"]], "history disagrees with NAV")
    return m


def rays(m,p,origin):
    """Ordinary first-unknown gain, and optimistic source sites up to (excluding) first veto."""
    first = frontier(m,origin)
    a,b = p["corner"]
    x,y = origin
    broad = set()
    for ray in RAYS:
        for group in ray:
            pts = [(x+i,y+j) for i,j in group]
            if any(q in m.veto for q in pts):
                break
            broad.update(q for q in pts if not p["source"][a-q[0],b-q[1]])
    require(first <= broad, "first frontier is not included in the broad source set")
    def mask(points):
        img = np.zeros((241,241), bool)
        for i,j in points:
            require(0<=a-i<=240 and 0<=b-j<=240, "ray outside map")
            img[a-i,b-j] = True
        return img
    return mask(first),mask(broad)


def forecast(p,m,pose,step):
    """No trajectory tail, next map, planner success label or oracle input is available here."""
    f = far(p["source"])
    ex = box(p["expired"])
    require(np.array_equal((f<=LIMIT)&(ex==0),p["v"][CORE]), "context validity mismatch")
    i,j = np.nonzero(p["me"][CORE]&~p["v"][CORE]&(ex==0))
    a,b = p["corner"]
    x,y = i+DEPTH,j+DEPTH
    gap = f[i,j]-LIMIT
    require(np.all(gap>0) and p["source"][x,y].all(),"not a spatial gap")
    origin = tuple(round(z/S) for z in pose[:2])
    origins = {"stay":origin}
    actual_readers = []
    if step is not None:
        d,w = step
        origins["step"] = (round((pose[0]+d*cos(pose[2]))/S), round((pose[1]+d*sin(pose[2]))/S))
        if d or w:
            _,keys = geometry((0.,0.),(*pose[:3],0),step)
            actual_readers = [(a-gx,b-gy,k,z) for gx,gy,k,z in sorted(keys)]
    by_origin = {}
    forecasts = {}
    for label,xy in origins.items():
        if xy not in by_origin:
            by_origin[xy] = rays(m,p,xy)
        first,broad = by_origin[xy]
        for kind,mask in (("first",first),("all",broad)):
            optimistic = far(p["source"]|mask)[i,j]
            require(np.all(optimistic<=f[i,j]), "non-monotone predicted union")
            forecasts[label+"_"+kind] = dict(mask=mask,optimistic=optimistic,hit=optimistic<=LIMIT,
                                                nearby=box(mask,31)[i,j])
        require(np.all(forecasts[label+"_all"]["optimistic"]<=forecasts[label+"_first"]["optimistic"]),
                "larger set increased far")
    require(not (p["source"][x,y]==0).any(), "center revisit could add a source")
    return dict(corner=(a,b),x=x,y=y,source=p["source"],gap=gap,fresh=p["fresh"][x,y],
                heading=yawbin(pose[2]),origins=origins,step=step,models=forecasts,readers=actual_readers)


def describe(mask,scored,passed,lost):
    return [int(mask.sum()),int((mask&scored).sum()),int((mask&passed).sum()),int((mask&lost).sum())]


def add_hist(hist,name,value,scored,passed):
    width = int(value.max(initial=0))+1
    totals = np.stack([np.bincount(value[m],minlength=width)
                       for m in (np.ones_like(scored),scored,passed)],axis=1)
    for z in np.flatnonzero(totals[:,0]):
        hist[name][int(z)] += totals[z]


def label(before,p,hist,examples,v,readback):
    a,b = before["corner"]
    dx,dy = p["corner"][0]-a,p["corner"][1]-b
    x,y = before["x"],before["y"]
    i,j = x+dx,y+dy
    require(np.all((i>=0)&(i<=240)&(j>=0)&(j<=240)), "next label missing from wire")
    measured = p["me"][i,j]
    scored = measured & p["v"][i,j]
    scores = p["s"][:,i,j]
    passed = scored & (scores[before["heading"]] >= .50)
    require(np.array_equal(scored,np.isfinite(scores[0])), "wrong next score label")
    # Align new source flags to the old world window. No complete next halo means unknown attribution.
    core = (i>=31)&(i<=209)&(j>=31)&(j<=209)
    known = scored & core
    current = before["source"]
    shifted = np.roll(p["source"],(-dx,-dy),axis=(0,1))
    added = shifted & ~current
    at = x-DEPTH,y-DEPTH
    def remaining(new):
        return far(current|new)[at]
    require((remaining(added)[known]<=LIMIT).all(), "new sources do not explain recovered score")
    mode = "translation" if readback["signed_m"] else "pivot" if readback["turn_rad"] else "stationary"
    result = dict(v=v,mode=mode,centers=len(x),scored=int(scored.sum()),lost=int((~measured).sum()),
                  pass_heading50=int(passed.sum()),pass_each50=(scores>=.50).sum(1).tolist(),
                  pass_each65=(scores>=.65).sum(1).tolist(),heading=before["heading"],
                  next_halo_unknown_scored=int((scored&~core).sum()),models={},
                  origins=before["origins"],center_fresh=describe(before["fresh"],scored,passed,~measured))
    result["reader_count"] = len(before["readers"])
    result["current_missing_readers"] = []
    all_scores = []
    for u,w,k,z in before["readers"]:
        require(0<=u+dx<=240 and 0<=w+dy<=240, "reader beyond published next map")
        value = float(p["s"][k,u+dx,w+dy])
        all_scores.append(bool(np.isfinite(value) and value>=z/100))
        if not (31<=u<=209 and 31<=w<=209):
            continue
        idx = np.flatnonzero((x==u)&(y==w))
        if len(idx):
            pos = idx.item()
            gx,gy = a-u,b-w
            off = OFF[k]
            result["current_missing_readers"].append(dict(gate=[gx,gy,k,z],scored=bool(scored[pos]),
                raw_pass=bool(scores[k,pos]>=z/100),far_now=int(before["gap"][pos]+LIMIT),
                prior_eligible=prior_inside((0.,0.),(gx,gy)) and prior_inside((0.,0.),(gx-off[0],gy-off[1])),
                forecasts={name:int(m["optimistic"][pos]) for name,m in before["models"].items()}))
    result["whole_reader_group_raw_pass"] = all(all_scores) if all_scores else None
    result["disagreements"] = {}
    for kind in ("first","all"):
        if "step_"+kind not in before["models"]:
            continue
        base = before["models"]["stay_"+kind]
        step = before["models"]["step_"+kind]
        result["disagreements"][kind] = dict(
            changed_sites=int((base["mask"]^step["mask"]).sum()),
            changed_far=int((base["optimistic"]!=step["optimistic"]).sum()),
            only_stay=describe(base["hit"]&~step["hit"],scored,passed,~measured),
            only_step=describe(step["hit"]&~base["hit"],scored,passed,~measured))
    add_hist(hist,"deficit",before["gap"],scored,passed)
    add_hist(hist,"fresh",before["fresh"].astype(int),scored,passed)
    for name,model in before["models"].items():
        hit,mask = model["hit"],model["mask"]
        optimistic = model["optimistic"]
        inside = remaining(added&mask)
        outside = remaining(added&~mask)
        require(np.all(inside>=optimistic), "fewer actual additions outperform optimistic mask")
        need_out = known & (inside>LIMIT)
        need_in = known & (outside>LIMIT)
        # Keep in-place, pure yaw and repeats. The ordinary path proxy gives them no new origin.
        origin,_ = name.split("_")
        ordinary_gain = int(before["models"][origin+"_first"]["mask"].sum())
        if origin=="step" and before["origins"]["step"]==before["origins"]["stay"]:
            ordinary_gain = 0
        result["models"][name] = dict(sites=int(mask.sum()),predicted=describe(hit,scored,passed,~measured),
            path_proxy=ordinary_gain, actual_inside_insufficient=int(need_out.sum()),
            zero_far=int((optimistic==0).sum()),unchanged_far=int((optimistic==before["gap"]+LIMIT).sum()),
            actual_outside_insufficient=int(need_in.sum()),both_indispensable=int((need_in&need_out).sum()),
            neither_indispensable=int((known&~need_in&~need_out).sum()))
        add_hist(hist,name+"_far",optimistic,scored,passed)
        add_hist(hist,name+"_nearby",model["nearby"],scored,passed)
        if name.endswith("_first"):
            add_hist(hist,origin+"_gain",np.full(len(x),ordinary_gain,dtype=int),scored,passed)
        for tag,test in (("miss",known&~hit),("false_positive",~scored&hit),("hit_needs_outside",need_out&hit),
                         ("hit_inside_required",need_in&hit)):
            key = name+"_"+tag
            if key in examples or not test.any():
                continue
            idx = int(np.flatnonzero(test)[0])
            u,w = int(x[idx]),int(y[idx])
            roi = np.s_[u-31:u+32,w-31:w+32]
            examples[key] = dict(v=v,world_xy=[a-u,b-w],source_origin=before["origins"][origin],
                far_now=int(before["gap"][idx]+LIMIT),far_optimistic=int(optimistic[idx]),
                next_halo_known=bool(core[idx]),far_old_plus_inside=int(inside[idx]) if core[idx] else None,
                far_old_plus_outside=int(outside[idx]) if core[idx] else None,
                added_inside=int((added[roi]&mask[roi]).sum()) if core[idx] else None,
                added_outside=int((added[roi]&~mask[roi]).sum()) if core[idx] else None,
                next_measured=bool(measured[idx]),next_scored=bool(scored[idx]),pass_heading50=bool(passed[idx]))
    return result


def ranking(group,positive,ascending):
    values = np.array([group[k] for k in sorted(group,reverse=not ascending)],dtype=float)
    n,p = values[:,0],values[:,positive]
    q = n-p
    if not p.sum() or not q.sum():
        return None
    return dict(auc=float(np.dot(p,q.sum()-np.cumsum(q)+q/2)/(p.sum()*q.sum())),
                ap=float(np.dot(p,np.cumsum(p)/np.cumsum(n))/p.sum()))


def summary(rows):
    out = {k:sum(r[k] for r in rows) for k in ("centers","scored","pass_heading50","lost","next_halo_unknown_scored",
                                                "reader_count")}
    out.update(transitions=len(rows),current_missing_readers=sum(len(r["current_missing_readers"]) for r in rows),
               models={},pass_each50=np.sum([r["pass_each50"] for r in rows],axis=0).tolist(),
               pass_each65=np.sum([r["pass_each65"] for r in rows],axis=0).tolist())
    missing = [q for r in rows for q in r["current_missing_readers"]]
    out["step_readers"] = dict(path_available="step_all" in rows[0]["models"],
        missing_visits=len(missing),unique_missing=len({tuple(q["gate"]) for q in missing}),
        prior_eligible=sum(q["prior_eligible"] for q in missing),
        next_scored=sum(q["scored"] for q in missing),next_raw_pass=sum(q["raw_pass"] for q in missing),
        groups_with_missing=sum(bool(r["current_missing_readers"]) for r in rows),
        next_group_raw_pass=sum(bool(r["current_missing_readers"]) and bool(r["whole_reader_group_raw_pass"]) for r in rows))
    for key in rows[0]["models"]:
        rr = [r["models"][key] for r in rows]
        stats = {name:sum(r[name] for r in rr) for name in ("zero_far","unchanged_far","actual_inside_insufficient","actual_outside_insufficient",
                                                            "both_indispensable","neither_indispensable")}
        count,tp,passed,lost = np.sum([r["predicted"] for r in rr],axis=0).tolist()
        stats.update(positive=count,true_positive=tp,false_positive=count-tp,false_negative=out["scored"]-tp,
                     pass_heading50=passed,predicted_then_lost=lost,precision=tp/count if count else None,
                     recall=tp/out["scored"] if out["scored"] else None)
        out["models"][key] = stats
    if "step_all" in out["models"]:
        out["equal_origin_frames"] = sum(r["origins"]["stay"]==r["origins"]["step"] for r in rows)
        out["disagreements"] = {}
        for kind in ("first","all"):
            rr = [r["disagreements"][kind] for r in rows]
            out["disagreements"][kind] = dict(
                frames_with_different_sites=sum(bool(q["changed_sites"]) for q in rr),
                frames_with_changed_prediction=sum(bool(q["only_step"][0]+q["only_stay"][0]) for q in rr),
                changed_far=sum(q["changed_far"] for q in rr),
                only_step=np.sum([q["only_step"] for q in rr],axis=0).tolist(),
                only_stay=np.sum([q["only_stay"] for q in rr],axis=0).tolist())
    return out


def audit(run):
    root = SIM/run
    path = root/"trajectory.jsonl"
    track = [json.loads(r) for r in path.read_text().splitlines()]
    with (root/"audit.jsonl").open() as stream:
        nav = [q["result"] for q in map(json.loads,stream) if q["topic"]=="navigation_status"]
    require("variance_profile:=cmu" in json.loads((root/"cmd.json").read_bytes()),"wrong profile")
    info = dict(run=run,trajectory_sha256=digest(path),audit_sha256=digest(root/"audit.jsonl"))
    hist = defaultdict(lambda:defaultdict(lambda:np.zeros(3,dtype=np.int64)))
    tiles,examples,rows = {},{},[]
    before = active = None
    index = 0
    stream_hash = sha256()
    first_ht = []
    for v,(h,o,raw_path) in enumerate(records(root,nav,info),1):
        t = v*TICK
        for raw in (h,o,raw_path):
            if raw is not None:
                stream_hash.update(sha256(raw).digest())
        first_ht.append(sha256(h).hexdigest())
        pose = track[v-1]["odom_xyyaw"]
        verdict = nav[v-1]
        check_odom(o,t,track[v-1])
        require(track[v-1]["stamp_ns"]==verdict["stamp_ns"]==t and verdict["version"]==v and
                same_pose(pose,verdict["measured_pose"]), "misaligned navigation")
        p = grid(h,t)
        if before is not None:
            if before["step"] is not None:
                require(abs(before["step"][0]-track[v-1]["signed_m"])<1.e-12 and
                        abs(before["step"][1]-track[v-1]["turn_rad"])<1.e-12, "Path did not predict actual motion")
            rows.append(label(before,p,hist,examples,v-1,track[v-1]))
        step = None
        if raw_path is not None:
            route = read_path(raw_path,t)
            require(len(route)==verdict["path_poses"] and bool(route)==verdict["ok"]
                    and (not route or same_pose(route[0],pose)), "bad Path")
            if active != route or track[v-1]["state"] != "tracking":
                index = int(len(route)>1)
            index,d,w = first_motion(pose,route,index)
            step = d,w
            active = route if index<len(route) else None
        m = admit(tiles,p,verdict)
        before = forecast(p,m,pose,step)
    require(len(rows)+1==len(nav), "incomplete labels")
    distribution = {name:dict(scored=ranking(group,1,name.endswith("_far") or name=="deficit"),
                              pass_heading50=ranking(group,2,name.endswith("_far") or name=="deficit"))
                    for name,group in hist.items()}
    groups = {name:summary([r for r in rows if r["mode"]==name]) for name in sorted({r["mode"] for r in rows})}
    return dict(**info,source_sequence_sha256=stream_hash.hexdigest(),ht_sha256=first_ht,
                ht_frames=len(nav),last_frame_without_next_label=len(nav),last_censored_centers=len(before["x"]),
                all=summary(rows),by_motion=groups,ranking=distribution,examples=examples,rows=rows)


if __name__ == "__main__":
    runs = [audit(run) for run in RUNS]
    overlap = {}
    for i,a in enumerate(runs):
        for b in runs[i+1:]:
            prefix = 0
            for x,y in zip(a["ht_sha256"],b["ht_sha256"]):
                if x!=y:
                    break
                prefix += 1
            overlap[a["run"]+" / "+b["run"]] = prefix
    print(json.dumps(dict(runs=runs,common_initial_ht_frames=overlap,
        model="Current me & ~v, no expired cells in 51^2, full 31-cell halo. Keep every pose. "
              "First frontier and optimistic pre-veto ray sources use common 96 x 2.4m supercover. "
              "No source loss assumed in necessity checks. Current center already a source. "
              "Score and body-heading channel >=.50 are raw next-map labels, not permission or execution. "
              "Predicted vectors = centers, next scored, pass_heading50, next unmeasured. "
              "Count the same center on different frames. No fitting, model inference or route ranking."),
        allow_nan=False,separators=(",",":")))
