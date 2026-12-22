"""Forensic report for the first unsealed Scout run. Never produces a paired score."""
from collections import Counter
from datetime import datetime
import json
from pathlib import Path
import sys

WS = Path(__file__).resolve().parents[3]
STUDY = WS / "evidence/exploration/tunnel120_study"
TESTS = STUDY / "build_frozen/src/scout_exploration/test"
sys.path.insert(0, str(TESTS))
from indoor391_compare import N, SCOUT, SETTINGS, describe, PROTOCOL
from tunnel_compare import lines, read, sha, check, terminal, observer, verify_steps, digest, TICK
from tunnel_observations import audit_observations, HT, ODOM
from tunnel_wire import audit_wire
from tunnel_metrics import metrics

BASE = Path("/mnt/data/scout_research_20261219/sim77")
RUN = BASE / "scout39_01"
RESULT = WS / "evidence/exploration/tunnel120/indoor391_result.json"


def journal(path, nav, index, feedback):
    """Validate the internal sequence and each available join. Do not invent an index for v77."""
    last, pending, issued, consumed = '0'*64, None, 0, 0
    matched, unknown, states = Counter(), [], Counter()
    for seq, r in enumerate(lines(path), 1):
        if seq == 1:
            first = r["wall_ns"]
        current = r.pop("sha256")
        check(r["seq"] == seq and r["prev"] == last and current == digest(r), "journal continuity")
        last = current
        if r["kind"] == "execution":
            check(pending is None and not r["exception"] and json.loads(r["raw"]) == feedback[consumed],
                  "published feedback discrepancy")
            msg, before = feedback[consumed], r["before"]
            accepted = (msg["path_stamp_ns"] == before["issued_ns"] and
                        msg.get("source_version",msg.get("version")) in (None,before["issued_version"]))
            check(accepted == r["accepted"], "different acceptance")
            states[str(accepted)] += 1
            consumed += 1
        elif r["kind"] == "join":
            check(pending is None and r["ns"] == (issued+1)*TICK, "wrong join")
            pending = r
            entry = index[str(r["ns"])]
            for key in ("ht","odom"):
                topic = "/scout/"+key
                if topic not in entry:
                    unknown.append(dict(version=issued+1,topic=topic,consumer_sha256=r["hashes"][key]))
                else:
                    check(entry[topic]["sha256"] == r["hashes"][key], "different CDR")
                    matched[topic] += 1
        else:
            issued += 1
            x = nav[issued-1]
            stable = {k:v for k,v in x.items() if k not in ("map_ms","planner_ms")}
            check(pending and r["kind"] == "issued" and r["ns"] == pending["ns"] == issued*TICK
                  and r["version"] == issued and r["study"]["policy"] == SCOUT
                  and r["stable_sha256"] == digest(stable)
                  and r["choice_sha256"] == digest(x.get("exploration_choice")), "different decision")
            pending = None
    check(issued == N and pending is None and consumed == len(feedback)
          and [(x["version"],x["topic"]) for x in unknown] == [(77,HT)], "different loss profile")
    return dict(events=seq, decisions=issued, accepted_feedback=states, first_wall_ns=first,
                final_unsealed_hash=last, exact_cdr_matches=matched, missing_from_archive=unknown)


def checkpoints(a,b):
    """Never subtract or extrapolate the two systems. Only b is a controller report."""
    def sample(seq,v):
        return dict(cells=seq[v-1], m2=seq[v-1]/625,
                    running_integral_m2_s=sum(x+y for x,y in zip(seq[:v-1],seq[1:v]))/12500)
    return [dict(version=v,time_s=(v-1)/10,tare_verified=sample(a,v),scout_controller=sample(b,v),
                 scout_independent_available=v<=76) for v in (1,5,51,76,77,78,101,151,201,230,236,251,301,351,391)]


def main():
    frozen = read(RESULT)
    check(frozen["complete"] is False and frozen["scout_minus_tare_m2_s"] is None
          and list(frozen["reports"]) == ["tare"] and "seal.json" in frozen["problems"][SCOUT],
          "expected specific incomplete comparison")
    tare = frozen["reports"]["tare"]
    recipe = read(STUDY/"tare_indoor.json")
    check(sha(STUDY/"tare_indoor.json") == "0b89bbbc1532b0d9ced5185b33db4f1c6016d172c2ce026adf5b05f55f934ae7"
          and recipe["protocol"] == PROTOCOL and read(RUN/"build.json") == dict(recipe["checked"],
              frame_budget=N,parent_frame_budget=1201,policy=SCOUT,adapter_manifest=recipe["tare"])
          and read(RUN/"cmd.json")[:-1] == SETTINGS+["policy:="+SCOUT], "configuration mismatch")
    fb = RUN/"feedback"
    tr = list(lines(fb/"trajectory.jsonl"))
    end = terminal(fb,tr,N)
    cap, run, sweep, release = [read(RUN/(s+".json")) for s in ("capture","result","sweep","released")]
    check(not cap["complete"] and run["reason"]=="incomplete" and not run["terminal_verified"]
          and not (fb/"seal.json").exists() and not (fb/"closed.json").exists()
          and release["GPU_use_released"] and not release["owned_simulations_running"]
          and sweep["ok"] and sweep["poses"]==N and sweep["mesh_sha256"]==PROTOCOL["mesh_sha256"]
          and sweep["trajectory_sha256"]==end["trajectory_sha256"], "unexpected terminal state")
    nav = [q["source_status"] for q in tr[1:]]+[end["source_status"]]
    observed = observer(RUN/"audit.jsonl",nav)
    wire = audit_wire(RUN,tr,nav)
    ht = audit_observations(RUN/"rejection_cdr.json", RUN/"rejection_cdr.zip",tr,intervals=N-1)
    digests = {prefix+ext:r[key+"_sha256"] for prefix,r in (("wire",wire),("rejection_cdr",ht))
               for ext,key in ((".zip","archive"),(".json","index"))}
    check(not wire["complete"] and wire["last_nav_text_sha256"] == end["source_status_sha256"]
          and wire["published_feedback_sha256"] == end["published_feedback_sha256"]
          and not wire["missing_action_versions"] and wire["checked_steps"]==N-1
          and digests == cap["files"] and ht["missing_cdr_versions"] == [77], "different archive")
    index = read(RUN/"rejection_cdr.json")["frames"]
    proof = journal(RUN/"planning_order.jsonl",nav,index,list(lines(fb/"published_feedback.jsonl")))
    actions = verify_steps(tr,nav,SCOUT)
    measured = metrics(tr,nav,cell_counts=ht["cell_counts"],intervals=N-1)
    check(not measured["complete"] and measured["integral_m2_s"] is None and measured["prefix_frames"]==76,
          "improper extrapolation")
    desc = describe(tr,nav,SCOUT)
    report = metrics(tr,nav,intervals=N-1)
    check(report.pop("complete") and not report["independent_counts"], "bad control record")
    desc.update(assigned_legs=len(report["dispatches"]),arrival_count=report["outcomes"].get("reached",0))
    same = dict(cdr=tare["initial_cdr"]=={k:e["sha256"] for k,e in index[str(TICK)].items()},
                pose=tare["initial_pose"]==tr[0]["odom_xyyaw"],cloud=tare["initial_cloud"]==tr[0]["cloud_sha256"],
                order=datetime.fromisoformat(tare["released_at"]).timestamp()*1.e9 < proof["first_wall_ns"])
    files = {n:sha(RUN/n) for n in ("planning_order.jsonl","feedback/terminal.json","feedback/trajectory.jsonl",
             "feedback/published_feedback.jsonl","audit.jsonl","result.json","capture.json","released.json",
             "sweep.json","build.json","cmd.json")}
    return dict(scope="Diagnostic only. Scout does not have a sealed paired result or an independent 39s score.",
                complete=False,paired_score=None,official_scout_integral=None,registered_result_sha256=sha(RESULT),
                files=files,system_input_alignment=same,capture=cap,run=run,sweep=sweep,terminal_locked=end["locked"],
                controller=desc,observer_navigation_only=observed,journal=proof,wire=wire,actual_steps=actions,
                independent_observations=ht,independent_prefix=measured,controller_only=report,
                checkpoints=checkpoints(tare["observations"]["cell_counts"],[x["measured_cells"] for x in nav]))


if __name__ == "__main__":
    print(json.dumps(main(),allow_nan=False,indent=2))
