"""Read-only frozen Indoor candidate audit. No planner, injected map, node or model.

Run instructions and limits are in evidence/exploration/path_ticks_receipts/context_candidates.md.
"""
from collections import Counter
from copy import deepcopy
from math import cos, sin
from pathlib import Path
import json
import sys
from zipfile import ZipFile

# Use the frozen gate and ingress code. Live navigation has since changed ingress tolerances.
WS = Path(__file__).resolve().parents[3]
FROZEN = WS / "evidence/sim/door_followup/frozen"
sys.path.insert(0, str(FROZEN / "src/scout_navigation"))
from scout_navigation import Mission
from scout_navigation.engine import check_motion, ingress, quantize
from scout_navigation.motion import advance, measured_sweep
from scout_navigation.storage import SIZE, record_footprint, update_undriven
from probe_receipts import (NAV, RUN, T, TICK, digest, lines, load, match, packet,
                            require, same, sample, template, world)
from probe_context import DEPTH, LIMIT, context

DETOUR = RUN.with_name("indoor_door_detour02")
MENU = NAV / "probe01_alternatives_full.jsonl"
PINS = {RUN: "f065c7fbf16e61267afdecde055748b962fbc864a473b3d892eb38fa8be8b786",
        DETOUR: "ddc84beaab8c154f94e62cdccb6dc11233609344ed684c43dab44e95ae14efe7"}


def bind(folder):
    history, idx, src = (load(folder / (name + ".json")) for name in
                         ("history", "rejection_cdr", "sources"))
    hashes = {}
    for name in ("trajectory.jsonl", "receipts.jsonl", "rejection_cdr.zip", "rejection_cdr.json"):
        hashes[name] = digest(folder / name)
        require(hashes[name] == history["sha256"][name], name)
    require(hashes["rejection_cdr.zip"] == idx["sha256"] == PINS[folder], "wrong archive")
    for name in ("terrain", "storage", "motion", "lattice", "prior", "messages", "detour",
                 *(("probe", "engine") if folder == RUN else ())):
        path = f"src/scout_navigation/scout_navigation/{name}.py"
        hashes[path] = digest(FROZEN / path)
        require(hashes[path] == src[path], path)
    t = lines(folder / "trajectory.jsonl")
    rows = lines(folder / "receipts.jsonl")
    require(len(t)-1 == len(rows) == idx["count"] == history["continuous_pairs"]
            and idx["tick_ns"] == TICK, "incomplete archive")
    for i, (q, p, r) in enumerate(zip(t, t[1:], rows), 1):
        x = p["source_status"]
        require(r == dict(topic="navigation_status", result=x) and i == x["version"] == p["source_version"]
                and i*TICK == q["stamp_ns"] == p["nav_ack_ns"] == p["source_plan_ns"]
                == x["stamp_ns"] == x["map_ns"] == x["plan_ns"]
                and p["stamp_ns"] == (i+1)*TICK, "unpaired receipt")
        a, b, h = q["odom_xyyaw"]
        ds, da = p["signed_m"], p["turn_rad"]
        require(same((a,b,h), x["measured_pose"]) and same(p["odom_xyyaw"], (p["x"],p["y"],p["yaw"]))
                and same((a+ds*cos(h),b+ds*sin(h),h+da), p["odom_xyyaw"])
                and abs(ds) <= .0600001 and abs(da) <= .1200001 and not (ds and da)
                and (x["ok"] or (not (ds or da or x["word"] or x["path_poses"]) and p["state"]=="stopped")),
                "motion does not match approval")
    return idx, t, hashes


def readers(u, cmd):
    return [(u[0]+dx, u[1]+dy, k, z) for dx,dy,k,z in template(u[2],cmd)[1]]


def gate(m, p, image, g):
    x,y,k,z = g
    wire = sample(p,g[:3])
    wire.pop("local_ge_050", None)
    status = "outside_crop"
    far = expiry = None
    if wire["in_crop"]:
        i,j = (120+round(a/T.S)-b for a,b in zip(p["xy"],(x,y)))
        status = "halo_unknown"
        if min(i,j,240-i,240-j) >= DEPTH:
            status = "interior"
            far, expiry = (int(a[i-DEPTH,j-DEPTH]) for a in image)
    value = wire.get("score")
    low = m.low.get(g[:3])
    return dict(gate=g, wire=wire, context=status, far=far, expired_in_window=expiry,
                deficit=None if far is None else max(0,far-LIMIT),
                wire_pass=None if value is None else value >= z/100,
                latest_low=None if value is None else value < z/100,
                min_below_065_through_frame=low,
                latched_below_gate=low is not None and low < z/100,
                hard_history=(x,y) in m.hard, veto=(x,y) in m.veto, direct=(x,y) in m.direct,
                layer_gate=m.layer.gates([g])[0])


def group(m, p, image, u, cmd):
    """Read every required gate, even when the first rejection short-circuits Layer."""
    why, key, _ = m.layer.check(u,cmd)
    g = [gate(m,p,image,r) for r in readers(u,cmd)]
    cells = {(u[0]+dx,u[1]+dy) for dx,dy in template(u[2],cmd)[2]}
    return dict(at=u, cmd=cmd, end=T.next_state(u,cmd), reason=why, first_key=key, readers=g,
                support=dict(required=len(cells), direct=len(cells & m.direct),
                             unsupported=len(cells - m.layer.support), hard=len(cells & m.hard),
                             veto=len(cells & m.veto), expired=len(cells & m.expired)))


def frozen_arm(m, p, image, measured, bridge, source, item, word, visit=None):
    root, end = tuple(item["root"]), tuple(item["end"])
    require(root == bridge["root"] and word, "wrong chart root")
    forward = m.layer.replay(root,word,audit=True)
    reverse_word = T.invert(word)
    back = m.layer.replay(end,reverse_word,audit=True)
    require(forward["ok"] and forward["end"] == end and back["ok"] and back["end"][:3] == root[:3],
            "invalid frozen route")
    pose = (*world(root),back["end"][3])
    inverse = []
    margin = min(bridge["margin"],forward["margin"],back["margin"])
    for d,a in reversed(bridge["actions"]):
        action = (-d,-a)
        reason,_,gap = check_motion(m.layer,pose,action)
        require(reason=="ok","unverified reverse ingress")
        margin = min(margin,gap)
        pose = advance(pose,action)
        inverse.append(action)
    require(same(pose,measured) and check_motion(m.layer,pose,(0.,0.))[0]=="ok","missed measured pose")
    x,y = end[:2]
    undriven = bool(m.tiles[x//SIZE,y//SIZE]["undriven"][y%SIZE,x%SIZE])
    result = dict(version=m.version, source=source, measured=measured, ingress=bridge["word"],
                  ingress_actions=bridge["actions"], root=root, word=word, end=end, undriven=undriven,
                  approach=forward, return_word=reverse_word, return_proof=back,
                  inverse_ingress=inverse, return_pose=pose, min_margin=margin,
                  immediate={c:group(m,p,image,end,c) for c in T.CMDS})
    if visit:
        require(undriven == item["undriven"] and abs(margin-item["margin"]) < 1e-9
                and forward["ns"] == item["ns"],"different offline certificate")
        result.update(first_greedy_pop=visit["pop"], first_greedy_word=visit["word"],
                      within_original_160=visit["pop"]<=160)
    else:
        require(reverse_word==item["return_word"] and list(back["end"])==item["return_end"],
                "different issued certificate")
        result["receipt_proof"] = item
    if "missing_reader" in item:
        c = word[-1]
        g = result["immediate"][c]
        require(c in "FR" and g["reason"]=="no_score" and list(g["first_key"])==item["missing_reader"]
                and g["support"]["unsupported"]==0, "unconfirmed first rejection")
        result["missing_command"] = c
    if "extension" in item:
        extension = item["extension"]
        onward = m.layer.replay(end,extension,audit=True)
        require(onward["ok"] and list(onward["end"])==item["extension_end"], "extension")
        undo = m.layer.replay(onward["end"],T.invert(extension)+reverse_word,audit=True)
        require(undo["ok"] and list(undo["end"])==item["extension_return_end"], "undo extension")
        result.update(extension=onward, extension_return=undo)
    return result


def issue(m, p, image, menu, tracks, visited):
    """Only the current snapshot, archived menu and contemporaneous decision receipts enter here."""
    i = m.version
    row = tracks[RUN][i]["source_status"]
    measured = tuple(row["measured_pose"])
    bridge,_ = ingress(m.layer,measured)
    require(bridge and bridge["word"]==menu["ingress"] and list(bridge["root"])==menu["root"]
            and menu["measured"]==list(measured) and update_undriven(m.tiles,visited)==row["untraversed_cells"],
            "ingress or measured footprint mismatch")
    arms = []
    visits = {tuple(v["end"]):v for v in menu["first_greedy_visit"]}
    for alt in menu["all_boundary_candidates"]:
        item = dict(alt,root=menu["root"])
        arms.append(frozen_arm(m,p,image,measured,bridge,"offline_full",item,item["word"],visits[tuple(item["end"])]))
    for run,track in tracks.items():
        r = track[i]["source_status"]
        if r["revalidated"]:
            continue
        proof = r.get("probe_proof") or r["detour_proof"]
        require(proof and proof["version"]==i and r["ok"] and r["status"]=="verified_prefix"
                and r["measured_pose"]==list(measured) and r["ingress"]==bridge["word"]
                and r["word"].startswith(r["ingress"]) and r["requested_goal"]==row["requested_goal"],
                "wrong live receipt")
        arms.append(frozen_arm(m,p,image,measured,bridge,run.name,proof,r["word"][len(r["ingress"]):]))
    return dict(version=i, offline_stats=menu["stats"], arms=arms,
                online={r.name:{k:t[i]["source_status"][k] for k in
                        ("prefix_source","revalidated","word","ingress","prefix_trials","planned_end")}
                        for r,t in tracks.items()})


def actual(track, arm):
    """Independent execution labels only. Reapproval does not authenticate the previous proof."""
    i = arm["version"]
    stop = next((j for j in range(i+1,len(track)) if not track[j]["source_status"]["revalidated"]
                 or track[j]["source_status"]["prefix_source"]!=track[i]["source_status"]["prefix_source"]),
                len(track))
    arrived = [j for j in range(i,len(track)+1) if same(track[j-1]["odom_xyyaw"],world(arm["end"]))]
    ticks = [dict(source=j, entity=j+1, ds=track[j]["signed_m"], da=track[j]["turn_rad"])
             for j in range(i,stop)]
    result = dict(assigned_until_exclusive=stop, owned_ticks=ticks, endpoint_entities=arrived)
    if not arm["ingress"]:
        result["geometric_prefix_including_replacements"] = match(track,i,arm["root"],arm["word"])
    result["inverse_lattice_word_executed_from_arrival"] = [
        j for j in arrived if j<len(track) and match(track,j,arm["end"],arm["return_word"])["complete"]]
    return result


def observe(m,p,image,arm):
    end, cmd = arm["end"],arm["missing_command"]
    group_now = group(m,p,image,end,cmd)
    gates = group_now["readers"]
    forward = m.layer.replay(arm["root"],arm["word"])
    back = m.layer.replay(end,arm["return_word"])
    return dict(version=m.version, atom=group_now["reason"],
                all_scored=all(r["wire"].get("score") is not None for r in gates),
                all_local_pass=all(r["wire_pass"] is True for r in gates),
                approach_ok=forward["ok"], return_ok=back["ok"],
                atom_and_original_roundtrip=forward["ok"] and back["ok"] and group_now["reason"]=="ok",
                scores=[r["wire"].get("score") for r in gates],
                contexts=[[r["context"],r["far"],r["expired_in_window"],r["wire"].get("fresh")]
                          for r in gates],
                gate_labels=[r["layer_gate"] for r in gates]),forward,back


def audit():
    index, tracks, hashes = {}, {}, {}
    for run in PINS:
        index[run],tracks[run],hashes[run.name] = bind(run)
    header,*batch = lines(MENU)
    require(header["archive"]==PINS[RUN] and [r["version"] for r in batch]==[719,720,721],"menu version")
    menus = {r["version"]:r for r in batch}
    diff = {}
    for topic in ("/scout/odom","/scout/ht"):
        diff[topic] = next(i for i in range(1,min(map(len,tracks.values())))
                           if len({idx["frames"][str(i*TICK)][topic]["sha256"] for idx in index.values()})>1)
    shared = min(diff.values())-1
    require(shared>=max(menus),"mismatched compared prefixes")
    for v in range(1,shared+1):
        a,b = (t[v]["source_status"] for t in tracks.values())
        require(all(a[k]==b[k] for k in ("measured_pose","direct","veto","scored",
                    "measured_cells","untraversed_cells","requested_goal")),"shared snapshot mismatch")
    batches, groups, labels, receipts = [], [], {}, {}
    visited, prev, branch = {}, None, None
    for run,track in tracks.items():
        m = branch
        rows, failures, stops = [], {}, []
        if run==DETOUR:
            rows = [r for r in labels[RUN.name]["series"] if r["version"]<=shared]
            failures = {k: {key:value for key,value in f.items() if key!="at_terminal_refusal"}
                        for k,f in labels[RUN.name]["first_invalidations"].items() if f["version"]<=shared}
        with ZipFile(run/"rejection_cdr.zip") as z:
            for i in range(1 if run==RUN else shared+1,len(track)):
                r = track[i]["source_status"]
                p = packet(z,index[run],i,track)
                pose = tuple(r["measured_pose"][:3])
                root = (*quantize(pose),r["measured_pose"][3])
                if m is None:
                    m = Mission("frozen",root,sim_prior=True,start_xy=(0.,0.))
                m.ingest_ht(p,task=m.task,parent=m.version,root=root)
                require(m.version==i and (len(m.direct),len(m.veto),len(m.scores),len(m.measured_seen))
                        ==(r["direct"],r["veto"],r["scored"],r["measured_cells"]), "map divergence")
                if i<=max(menus):
                    record_footprint(visited,measured_sweep(prev,pose))
                    prev = pose
                if i<min(menus):
                    continue
                image = context(p)[2:]
                if i in menus:
                    q = issue(m,p,image,menus[i],tracks,visited)
                    batches.append(q)
                    if i==min(menus):
                        groups = [arm for arm in q["arms"] if arm["source"]=="offline_full"]
                if run==RUN and i==shared:
                    branch = deepcopy(m)
                for j,arm in enumerate(groups):
                    obs,fwd,back = observe(m,p,image,arm)
                    rows.append(dict(arm=j,**obs))
                    for key,proof in (("forward",fwd),("return",back)):
                        tag = f"{j}_{key}"
                        if not proof["ok"] and tag not in failures:
                            failures[tag] = dict(version=i, replay=proof,
                                group=group(m,p,image,proof["at"],proof["cmd"]))
                if not r["ok"]:
                    stops.append(dict(version=i, receipt=r["status"], trials=r["prefix_trials"],
                                      counts=dict(Counter(reason for _,reason in r["prefix_trials"])),
                                      motion=[track[i]["signed_m"],track[i]["turn_rad"]]))
                    if len(stops)==1:
                        require(r==load(run/"first_rejection.json"), "different terminal refusal")
                        for tag, failure in list(failures.items()):
                            f = failure["replay"]
                            failure["at_terminal_refusal"] = group(m,p,image,f["at"],f["cmd"])
        def summarize(j):
            group_rows = [r for r in rows if r["arm"]==j]
            require([r["version"] for r in group_rows]==list(range(719,len(track))),"label gap")
            return {key:next((r["version"] for r in group_rows if predicate(r)),None)
                    for key,predicate in (("first_joint_score",lambda r:r["all_scored"]),
                        ("first_joint_local_pass",lambda r:r["all_local_pass"]),
                        ("first_atom_ok",lambda r:r["atom"]=="ok"),
                        ("first_atom_and_roundtrip_ok",lambda r:r["atom_and_original_roundtrip"]),
                        ("first_route_invalid",lambda r:not r["approach_ok"] or not r["return_ok"]))}
        summary = [summarize(j) for j in range(len(groups))]
        for j,stats in enumerate(summary):
            require(stats["first_route_invalid"] == min(
                    (f["version"] for k,f in failures.items() if k.startswith(f"{j}_")),default=None),
                    "inconsistent first rejection")
        labels[run.name] = dict(first_invalidations=failures, summary=summary, series=rows)
        receipts[run.name] = dict(versions=len(track)-1, terminal=stops)
    for b in batches:
        for arm in b["arms"]:
            if arm["source"]!="offline_full":
                arm["execution"] = actual(tracks[RUN.with_name(arm["source"])],arm)
            else:
                arm["subsequent_exact_endpoint_entities_on_probe01"] = [
                    j for j in range(b["version"],len(tracks[RUN])+1)
                    if same(tracks[RUN][j-1]["odom_xyyaw"],world(arm["end"]))]
    return dict(hashes=hashes, menu_sha256=digest(MENU), first_different_cdr=diff,
                shared_input_through=shared, batches=batches, labels_by_observed_run=labels, receipts=receipts,
                label_index="Index into v719 offline_full arms in file order. Context columns are location, far, expired_count, fresh. Labels are fixed-coordinate observations on each actual trajectory, never counterfactual execution. atom_and_original_roundtrip checks the missing atom separately from both ORIGINAL v719 words from the frozen root and endpoint. It does not reroute from a later measured pose or prove a return from beyond the missing atom.")


if __name__=="__main__":
    print(json.dumps(audit(),allow_nan=False,separators=(",",":")))
