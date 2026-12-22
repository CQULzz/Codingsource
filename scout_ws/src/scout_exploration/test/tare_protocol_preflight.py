"""CPU-only checks of registered dispatch comparisons. No new measurements."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from tare_register import (FOUR, ROOT, MODES, ORDER, assignment, commitments, registered,
                           compare, controls_at_fork, mechanism, read, sha, check, load_module)
from test_tare_handoff_check import case


def main():
    recipes=registered()
    trial=Path("/mnt/data/scout_research_20261219/sim77")
    old=trial/"tare39_01"
    raw=controls_at_fork(old)
    check(len(raw)==390 and not mechanism(raw,raw)["matched_control_fork"],"false mechanism for a tie")
    # Compare identical archived records as a negative control. These are not two launches.
    check(sum(bool(x["native_geometry"]) for x in raw)==78,"native group count")
    tests={}
    for mode in ("same_lattice","first_translation"):
        module=load_module(ROOT/("tare_v31b_"+mode)/"experiments/tare/sim_live_check.py")
        plans,track,native=case(mode)
        test=module.verify_handoffs(plans,track,mode,native=native)
        record=assignment(plans,track)
        moves=commitments(plans,track)
        check(record["proposed"]==2 and record["used_geometry"]==1,"incorrect attribution")
        if mode=="first_translation":
            check(record["queue_only"]==[10] and moves["outcomes"]=={"translated":1} and
                  moves["episodes"][0]["first_actual_translation"]==11,"failed commitment check")
        else:
            check(record["queue_only"]==[] and not moves["episodes"],"incorrect queue detection")
        tests[mode]=dict(checker=test,attribution=record,commitments=moves)
    # Four fresh, distinct folders are required. Archived runs cannot satisfy the new manifest.
    with TemporaryDirectory(prefix="scout_indoor_admission_") as tmp:
        dirs=[old,Path(tmp)/"a",Path(tmp)/"b",trial/"scout39_01"]
        denied=compare(dirs)
        check(not denied["complete"] and denied["contrasts"] is None and len(denied["problems"])==4 and
              all(denied["problems"][k]=="different parent build or scene" for k in ("refresh",ORDER[-1])),
              "old or missing study accepted")
    return dict(catalog_sha256=sha(FOUR),mode_sha256={m:r["source_sha256"] for m,r in recipes.items()},
        scope="CPU protocol fixtures are not measurements. Prior actual trace used only as a negative control.",
        identical_record_tie=mechanism(raw,raw),groups_in_legacy=78,old_runs_rejected=True,
        missing_runs_rejected=True,protocol_fixtures=tests,no_online_outcome=True)


if __name__=="__main__":
    print(json.dumps(main(),indent=2,allow_nan=False))
