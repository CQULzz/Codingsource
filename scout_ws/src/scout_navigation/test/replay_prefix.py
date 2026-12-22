"""Rebuild a real prefix run and check the following entity step on the issuing HT map."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import dist
from pathlib import Path

from diagnose_prefix import zipped, events, GridMap, Odometry, decode_grid, xytheta
from scout_navigation.engine import Engine, check_motion
from scout_navigation.motion import angle, advance, geometry, name, centre
from scout_navigation import lattice as T
from readers import enumerate_readers


def replay(folder):
    rows = events(folder)
    trace = {r["stamp_ns"]:r for r in map(json.loads,(folder/"trajectory.jsonl").read_text().splitlines())}
    record = json.loads((folder/"rejection_cdr.json").read_text())
    source = folder/"rejection_cdr.zip"
    assert sha256(source.read_bytes()).hexdigest() == record["sha256"]
    assert record["count"] == len(record["frames"])
    lookup={r["stamp_ns"]:r for r in rows}
    assert len(lookup)==len(rows)
    common=0
    while (common+1)*100000000 in lookup and str((common+1)*100000000) in record["frames"]:
        common+=1
    assert common>0
    goal = rows[0]["requested_goal"]
    e = Engine(",".join(map(str,goal)),sim_prior=True,
               search_profile=rows[0].get("search_profile","baseline"),
               prefix_profile=rows[0].get("prefix_profile","progress"))
    counts, events_out, seen = Counter(), [], 0
    for i,pair in enumerate(zipped(source),1):
        if i>common:
            break
        old = lookup[i*100000000]
        od = pair[Odometry]
        packet = decode_grid(pair[GridMap])
        ns = int(packet["ns"])
        assert ns == i*100000000 == old["stamp_ns"] and goal == old["requested_goal"]
        v=od.twist.twist.linear.x
        e.ingest(packet,xytheta(od.pose.pose),gear=(1 if v>0 else -1) if abs(v)>.025 else None)
        row = e.plan()
        m = e.mission
        for key in ("version","status","word","path_m","changes","intermediate","prefix_source",
                    "directional_gates","swept_support_cells","swept_hard_cells","swept_unsupported_cells",
                    "at_final_goal","measured_cells","hard_cells","detour_proof"):
            assert json.loads(json.dumps(row.get(key)))==old.get(key), (i,key,row.get(key),old.get(key))
        assert not row["swept_unsupported_cells"] and not row["swept_hard_cells"]
        counts[row["status"]] += 1
        if row["status"]!="revalidated":
            events_out.append({k:row[k] for k in ("version","stamp_ns","status","measured_pose","measured_cells",
                        "intermediate_target","prefix_source","remaining_goal_m","detour_proof","why",
                        "word","prior_gates","swept_measured_cells","swept_prior_cells","changes")})
        if row["status"]=="verified_prefix" and row["prefix_source"]=="observation_detour":
            proof=row["detour_proof"]
            assert proof["version"]==i and e.result["end"]==proof["end"]
            for extension in ("",proof["extension"]+T.invert(proof["extension"])):
                check=m.layer.replay(proof["end"],extension+proof["return_word"],audit=True)
                assert check["ok"] and check["end"][:3]==m.root[:3]
        assert row["measured_cells"]>=seen
        seen=row["measured_cells"]
        nxt=trace.get(ns+100000000)
        if nxt is None:
            counts["no_next_sample"]+=1
            continue
        action=(nxt["signed_m"],nxt["turn_rad"])
        if not any(action):
            counts["stationary"]+=1
            continue
        assert old["ok"] and old["word"] and name(action) == old["word"][0]
        assert nxt["nav_ack_ns"] == ns == nxt["source_plan_ns"]
        assert nxt["source_version"] == i
        assert check_motion(m.layer,e.measured,action)[0]=="ok"
        p=advance(e.measured,action)
        end=nxt["x"],nxt["y"],nxt["yaw"]
        assert dist(p[:2],end[:2])<1.e-7 and abs(angle(p[2]-end[2]))<1.e-7
        body, keys = geometry((0.,0.),e.measured,action)
        independent = enumerate_readers(e.measured[:3],end,name(action))
        assert independent <= keys and all(q in m.layer.support and q not in m.veto for q in body)
        assert all(centre(k) in m.layer.support and k[:2] in m.layer.support for k in independent)
        assert m.layer.gates(independent)[0]=="ok"
        counts["moving"]+=1
        counts["actual_sweep_with_prior"]+=int(bool(body-m.direct))
        counts["actual_gate_reads"]+=len(independent)
        counts["actual_prior_reads"]+=sum(k[:2] not in m.scores for k in independent)
    assert sum(counts[k] for k in ("stationary","moving","no_next_sample")) == common
    return dict(scope="recorded ROS and entity measurements, checked against each issuing map",
                source=folder.name,sha256=record["sha256"],frames=common,reports=counts,
                recorded_reports=len(rows), recorded_pairs=record["count"],entity_readbacks=len(trace),
                excluded_report_ns=sorted(ns for ns in lookup if ns>common*100000000),
                last_checked_pose=[nxt["x"],nxt["y"],nxt["yaw"]] if nxt else e.measured[:3],
                last_at_final_goal=lookup[common*100000000]["at_final_goal"],decisions=events_out)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder",type=Path)
    print(json.dumps(replay(p.parse_args().folder),allow_nan=False,indent=2))
