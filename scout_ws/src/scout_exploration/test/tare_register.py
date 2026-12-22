"""Register and score separate Indoor dispatch experiments against v3.1. Never launch ROS.

Use the frozen scorer and the same parent installation for both systems.
Only an identical first observation, a verified dispatch audit and the registered
order permit a four-system contrast. The common installation remains read-only.
"""
from argparse import ArgumentParser
from collections import Counter
from datetime import datetime
import json
from pathlib import Path
import sys
from zipfile import BadZipFile

HERE=Path(__file__).resolve().parent
FROZEN=HERE.parents[2]/"evidence/exploration/tunnel120_v3_1/build_frozen/src/scout_exploration/test"
sys.path.insert(0,str(FROZEN))
import indoor391_compare as scorer
from tare_stage import MODES, BUILD, STUDY, TOOLS, ROOT, file_set, stage, sha, load_module, check
from tunnel_compare import read, lines

CHECKED="197fcd3e514458a33b0a542cb0e9f6010b2f06459997f38b11fb6dc4cdc05150"
BINDER="tare_indoor.json"
PINNED=("tare_handoff.py","tare_handoff_check.py","tare_stage.py","tare_register.py",
        "test_tare_handoff.py","test_tare_handoff_check.py","tare_contract_preflight.py",
        "tare_handoff_preflight.py","tare_protocol_preflight.py")
SYSTEM="pair_path_ticks"
ORDER=(*MODES,SYSTEM)
FOUR=ROOT/"tare_handoff/four391_v31b.json"
EXPERIMENT=dict(order=list(ORDER),scout_manifest="first_translation",shared_scout_runs=1,
                all_arms_required=True,repeat_count=1,sim_task_seconds=39,
                original_algorithm_unchanged=True,main_contrast="first_translation minus refresh",
                mechanism_contrasts=["same_lattice minus refresh","first_translation minus same_lattice"],
                system_contrast="pair_path_ticks minus first_translation",
                matching_before_control_fork=["original_ht_odom","cloud","pose","native_geometry","live_proposal"],
                primary_mode="first_translation",mechanism_control="same_lattice",
                reference_mode="refresh",combine=False,old_runs_eligible=False,
                group_period_scans=5,live_goal_versions=5,controller_hz=10,
                max_first_translation_search=150,never_extend_deadline=True,
                motion_origin_separate_from_permit=True,first_four_wait_included=True,
                require_identical_initial_pose_cloud_and_cdr=True,require_order=True,
                separate_system="native TARE proposals plus Scout navigation and executor",
                original_tare_follower=False,postfork_replay_for_outcome=False)


def parent():
    check(FROZEN==BUILD/"src/scout_exploration/test" and Path(scorer.__file__).resolve().parent==FROZEN and
          sha(STUDY/"checked.json")==CHECKED,"not the approved study or scorer")
    common=read(STUDY/"checked.json")
    check(all(common[k]==v for k,v in scorer.identity(STUDY).items()) and
          sha(BUILD/"install/scout_sim/lib/libscout_aede.so")==common["plugin_sha256"],"changed parent")
    for line in (STUDY/"sources.sha256").read_text().splitlines():
        h,k=line.split(None,1)
        check(sha(BUILD/k)==h,"different frozen source "+k)
    return common


def registration(folder,mode):
    check(mode in MODES and folder.resolve()==ROOT/("tare_v31b_"+mode) and not folder.is_symlink(),
          "use the registered, isolated mode directory")
    common=parent()
    origin=read(folder/"source.json")
    raw,prior=file_set(mode)
    files=folder/"experiments/tare"
    check(origin["mode"]==mode and origin["study_sha256"]==common["study_sha256"] and
          origin["original_adapters"]==prior["adapters"] and
          origin["experiment_sha256"]=={n:sha(HERE/n) for n in PINNED[:3]} and
          set(origin["changed"])=={"sim_bridge.py","sim_planner.py","sim_live_check.py"} and
          all((files/k).read_bytes()==b for k,b in raw.items()),"changed dispatch overlay")
    sys.path.insert(0,str(TOOLS))
    inventory=load_module(TOOLS/"tare_control.py").inspect(folder,"indoor")
    check(inventory==origin["tare"] and inventory["assets"]==prior["assets"] and
          inventory["mesh_sha256"]==scorer.MESH,"wrong adapter, mesh or native binaries")
    return dict(schema="indoor391_dispatch_v31",dispatch=mode,experiment=EXPERIMENT,
                protocol=dict(scorer.PROTOCOL,order=list(ORDER)),checked=common,tare=inventory,
                parent_checked_sha256=CHECKED,source_sha256=sha(folder/"source.json"),
                tools_sha256={k:sha(HERE/k) for k in PINNED})


def verify(folder,mode):
    expected=registration(folder,mode)
    check(read(folder/BINDER)==expected,"different dispatch registration")
    return expected


def freeze(mode):
    folder=ROOT/("tare_v31b_"+mode)
    check(not folder.exists(),"never overwrite a registration")
    stage(mode,folder)
    recipe=registration(folder,mode)
    with (folder/BINDER).open("x") as f:
        print(json.dumps(recipe,indent=2,allow_nan=False),file=f)
    return verify(folder,mode)


def assignment(plans,track):
    """Retain the live-group view, and separately credit the actual route's source."""
    groups={}
    ticks=Counter()
    for v,(plan,q) in enumerate(zip(plans[:-1],track[1:]),1):
        p,h=plan["tare"],plan["navigation"]["handoff"]
        if p["state"]=="new":
            groups[v]=dict(proposed=v,permitted=[],motion=[],queued=[],applied=[],translation=[],
                           tracking_arrivals=[],exact_arrivals=[])
        for key,name in (("permit_source","permitted"),("motion_source","motion"),
                         ("pending_source","queued"),("applied_source","applied")):
            source=h[key]
            if source is not None:
                groups[source][name].append(v)
        if h["pending_source"] is not None:
            ticks["queue"]+=1
        if h["motion_source"] is None:
            ticks["no_permit"]+=1
            continue
        owner=groups[h["motion_source"]]
        ticks["prior_motion" if h["motion_source"]!=h["permit_source"] else "current_motion"]+=1
        if q["signed_m"]:
            owner["translation"].append(v)
        if q["state"]=="reached":
            owner["tracking_arrivals"].append(v+1)
            if plan["navigation"].get("at_final_goal"):
                check(h["applied_source"]==h["motion_source"]==p["source_frame"],"false exact arrival")
                owner["exact_arrivals"].append(v+1)
    return dict(intervals=len(track)-1,counts=dict(ticks),groups=list(groups.values()),
                proposed=len(groups),used_geometry=sum(bool(g["motion"]) for g in groups.values()),
                queue_only=[v for v,g in groups.items() if g["queued"] and not g["applied"]],
                physically_translated=sum(bool(g["translation"]) for g in groups.values()),
                reached_motion_groups=sum(bool(g["tracking_arrivals"]) for g in groups.values()),
                reached_exact_groups=sum(bool(g["exact_arrivals"]) for g in groups.values()))


def bind_handoffs(folder,arm,mode):
    loc=arm/"bridge/evidence/tare"/arm.name
    checker=load_module(folder/"experiments/tare/sim_live_check.py")
    plans=list(lines(loc/"decisions.jsonl"))
    track=list(lines(arm/"feedback/trajectory.jsonl"))
    log=list(lines(loc/"native.jsonl"))
    audit=checker.verify_handoffs(plans,track,mode,native=log)
    check(read(loc/"request.json")["dispatch"]==mode and audit["intervals"]==scorer.N-1 and
          read(arm/"native_check.json")["handoffs"]==audit==read(arm/"feedback/seal.json")["chain"]["handoffs"],
          "different dispatch receipt or registration")
    return dict(checks=audit,attribution=assignment(plans,track),commitment=commitments(plans,track))


def catalog(recipes):
    check(list(recipes)==list(MODES) and all(recipes[m]["experiment"]==EXPERIMENT and
          recipes[m]["protocol"]==recipes[MODES[0]]["protocol"] and
          recipes[m]["checked"]==recipes[MODES[0]]["checked"] and
          recipes[m]["tare"]["assets"]==recipes[MODES[0]]["tare"]["assets"] for m in MODES),
          "different conditions between modes")
    common=recipes[MODES[0]]["tare"]["adapters"]
    reference=ROOT/("tare_v31b_"+MODES[0])/"experiments/tare"
    for mode in MODES[1:]:
        changed={k for k,h in recipes[mode]["tare"]["adapters"].items() if h!=common[k]}
        check(changed=={"sim_planner.py","sim_live_check.py"},"unexpected mode-specific source")
        folder=ROOT/("tare_v31b_"+mode)/"experiments/tare"
        for name in changed:
            a=(reference/name).read_text()
            b=(folder/name).read_text()
            # Two planner constants and one verifier constant. Keep shared logic byte-identical.
            for before in (("dispatch=", "make_engine(SimBridge(stream,native),")
                           if name=="sim_planner.py" else ("request['dispatch']==",)):
                old=before+repr(MODES[0])
                check(a.count(old)==1,"missing mode binding")
                a=a.replace(old,before+repr(mode))
            check(a==b,"source changed beyond explicit selector and checker")
    return dict(schema="indoor391_dispatch_four_v31",experiment=EXPERIMENT,protocol=recipes[MODES[0]]["protocol"],
                checked_sha256=CHECKED,manifest_sha256={m:sha(ROOT/("tare_v31b_"+m)/BINDER) for m in MODES},
                admission="Fresh, independent launches only. Each version is 100 ms. Last observation only.",
                execution_bound_to_sim_window=True)


def registered():
    recipes={m:verify(ROOT/("tare_v31b_"+m),m) for m in MODES}
    check(read(FOUR)==catalog(recipes),"four-arm catalog mismatch")
    return recipes


def controls_at_fork(folder):
    """Compare raw inputs and upstream geometry, excluding runtime and receipt wall clocks."""
    out=folder/"bridge/evidence/tare"/folder.name
    track=list(lines(folder/"feedback/trajectory.jsonl"))
    plans=list(lines(out/"decisions.jsonl"))
    native=[{} for _ in plans]
    for e in lines(out/"native.jsonl"):
        kind=e["event"]
        if kind in ("way_point","local_path","global_path","exploration_finish"):
            native[e["index"]-1][kind]=e.get("xyz",e.get("data"))
    items=[]
    for plan,q,after,geom in zip(plans,track,track[1:],native):
        p=plan["tare"]
        items.append(dict(original_ht_odom=[plan["cdr_sha256"][k] for k in ("/scout/ht","/scout/odom")],
                          cloud=q["cloud_sha256"],pose=q["odom_xyyaw"],native_geometry=geom,
                          live_proposal=[p[k] for k in ("source_frame","valid_through","state","reset","goal")],
                          path=plan["path"],control=[after["signed_m"],after["turn_rad"]]))
    return items


def mechanism(a,b):
    check(len(a)==len(b)==390,"incomplete fork history")
    first={k:next((v for v,(x,y) in enumerate(zip(a,b),1) if x[k]!=y[k]),None) for k in a[0]}
    cut=first["control"] or len(a)
    match=all(first[k] is None or first[k]>cut for k in EXPERIMENT["matching_before_control_fork"])
    return dict(first_difference_version=first,compared_through_source=cut,inputs_equal_to_first_control=match,
                matched_control_fork=bool(match and first["control"]),upstream_runtime_ignored=True)


def commitments(plans,track):
    episodes={}
    for v,(plan,after) in enumerate(zip(plans,track[1:]),1):
        h=plan["navigation"]["handoff"]
        if not h["transferred"] or h["rule"]!="first_translation":
            continue
        old=h["original_dispatch"]
        owner=old["issued"]
        group=episodes.setdefault(owner,dict(issued=owner,first_transfer=v,last_transfer=v,
             deadline=old["first_due"],motion_source=old["source"],first_actual_translation=None))
        group["last_transfer"]=v
        if after["signed_m"]:
            check(v<=group["deadline"] and group["first_actual_translation"] is None,"late or duplicate first move")
            group["first_actual_translation"]=v
    for g in episodes.values():
        i=g["last_transfer"]
        g["end"]=("translated" if g["first_actual_translation"] else "censored" if i==len(track)-1
                  else "deadline" if i==g["deadline"] else "withdrawn_or_replanned")
        g["next_rule"]=plans[i]["navigation"]["handoff"]["rule"] if i<len(track)-1 else None
    return dict(episodes=list(episodes.values()),outcomes=dict(Counter(g["end"] for g in episodes.values())))


def compare(paths):
    recipes=registered()
    check(len(paths)==4 and len({p.resolve() for p in paths})==4,"four distinct run folders required")
    out=dict(protocol=recipes[MODES[0]]["protocol"],experiment=EXPERIMENT,complete=False,
             catalog_sha256=sha(FOUR),reports={},problems={},contrasts=None,mechanism=None)
    origins={}
    for name,path in zip(ORDER,paths):
        try:
            mode=name if name in MODES else EXPERIMENT["scout_manifest"]
            row=scorer.arm(path,"tare" if name in MODES else SYSTEM,recipes[mode])
            if name in MODES:
                row["dispatch_audit"]=bind_handoffs(ROOT/("tare_v31b_"+mode),path,mode)
                row["controller"]["arrival_attribution"]="live group only. See dispatch_audit for actual motion source."
                origins[name]=controls_at_fork(path)
            out["reports"][name]=row
        except (OSError,ValueError,KeyError,TypeError,AssertionError,IndexError,BadZipFile) as exc:
            out["problems"][name]=str(exc)
    if not out["problems"]:
        rows=out["reports"]
        ref=rows[MODES[0]]
        same=all(r[k]==ref[k] for r in rows.values() for k in ("initial_cdr","initial_pose","initial_cloud"))
        ordered=all(datetime.fromisoformat(rows[a]["released_at"]).timestamp()*1e9<rows[b]["first_wall_ns"]
                    for a,b in zip(ORDER,ORDER[1:]))
        out.update(same_initial_measurement=same,registered_order=ordered,complete=same and ordered)
        if out["complete"]:
            out["contrasts"]={}
            out["mechanism"]={}
            for key in [EXPERIMENT["main_contrast"],*EXPERIMENT["mechanism_contrasts"],EXPERIMENT["system_contrast"]]:
                a,b=key.split(" minus ")
                left,right=rows[a]["metrics"],rows[b]["metrics"]
                out["contrasts"][key]=dict(integral_m2_s=(left["twice_cell_sum"]-right["twice_cell_sum"])/12500,
                                           last_m2=round(left["last_m2"]-right["last_m2"],7))
                if a in origins:
                    out["mechanism"][key]=mechanism(origins[a],origins[b])
    return out


if __name__=="__main__":
    cli=ArgumentParser(description=__doc__)
    cli.add_argument("command",choices=("freeze","verify","compare"))
    cli.add_argument("arms",nargs="*",type=Path)
    a=cli.parse_args()
    if a.command=="compare":
        report=compare(a.arms)
    else:
        check(not a.arms,"no run folders for registration")
        if a.command=="freeze":
            check(not FOUR.exists() and all(not (ROOT/("tare_v31b_"+m)).exists() for m in MODES),"new folders only")
            all_modes={m:freeze(m) for m in MODES}
            candidate=catalog(all_modes)
            with FOUR.open("x") as f:
                print(json.dumps(candidate,indent=2,allow_nan=False),file=f)
        recipes=registered()
        report=dict(catalog=str(FOUR),sha256=sha(FOUR),registrations=catalog(recipes),online_trial=False)
    print(json.dumps(report,indent=2,allow_nan=False))
    if a.command=="compare" and not report["complete"]:
        raise SystemExit(2)
