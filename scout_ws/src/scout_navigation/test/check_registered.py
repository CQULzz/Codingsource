"""Replay and independently audit 48 fixed/55 locked profiles on the saved observations."""
import json
from pathlib import Path

from readers import enumerate_readers
from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine, swept_cells
from scout_navigation.motion import centre


def check(base, goal, count, previous):
    ref = [json.loads(line) for line in open(base/"navigation"/previous)]
    e = Engine(goal)
    changed = []
    for i in range(1, count+1):
        f = base/"perception/registered"/f"frame_{i:04d}.npz"
        e.ingest(*load_packet(f))
        row = e.plan()
        old = ref[i-1]
        assert row["stamp_ns"] == old["stamp_ns"] and row["version"] == old["version"]
        if row["status"] != old["status"] or row["word"] != old["word"]:
            changed.append(i)
        m = e.mission
        checked = []
        for kind, path, word in (("recorded", old["path"], old["word"]),
                                 ("corrected", e.path, e.word)):
            if not path:
                continue
            assert len(path) == len(word)+1
            unique, gates = set(), set()
            for a,b,c in zip(path,path[1:],word):
                unique.update(enumerate_readers(a,b,c))
            body = swept_cells(path, word, gates)
            missing = sorted(unique - gates)
            assert not missing, (i, missing)
            assert all(q in m.direct for q in body)
            errors = []
            for x,y,k,z in unique:
                key = x,y,k,z
                scores = m.scores.get((x,y))
                if (((x,y) not in m.direct or centre(key) not in m.direct)
                        or scores is None or float(scores[k]) < z/100):
                    errors.append(key)
            checked.append(dict(profile=goal, version=i, stamp_ns=m.ns, route=kind,
                                action_count=len(word), swept_cells=len(body),
                                independent_gates=len(unique), production_gates=len(gates),
                                original_gate_count=old.get("directional_gates"),
                                coverage_cells=len(m.measured_seen),
                                untraversed_cells=e.untraversed_cells,
                                unsupported_or_low=errors, path_m=row["path_m"],
                                word=word))
        for sample in checked:
            print(json.dumps(sample, allow_nan=False), flush=True)
    print(json.dumps(dict(profile=goal, pages=count, changed_status_or_action_word=changed)))


if __name__ == "__main__":
    base = Path(__file__).resolve().parents[3]/"evidence"
    check(base, "0.08,4.36,1.5707963267948966", 48, "registered_fixed48_final.jsonl")
    check(base, "auto", 55, "registered_locked.jsonl")
