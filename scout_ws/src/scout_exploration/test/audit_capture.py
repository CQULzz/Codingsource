"""Replay exact paired CDR observations and confirmed execution events offline."""
import argparse
from hashlib import sha256
import json
from math import dist
from pathlib import Path
from zipfile import ZipFile

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

from scout_navigation.engine import Engine
from scout_navigation.messages import decode_grid, stamp_ns, xytheta
from scout_exploration import report
from scout_exploration.path_value import samples, views, union
from route_factorial import audit_current


def read_nav(path):
    with (path/"audit.jsonl").open() as f:
        for x in map(json.loads,f):
            if x["topic"] == "navigation_status":
                yield x["result"]


def paired(path):
    info = json.loads((path/"observations.json").read_text())
    zipped = path/"observations.zip"
    if info["tick_ns"] != 100_000_000 or sha256(zipped.read_bytes()).hexdigest() != info["sha256"]:
        raise ValueError("wrong timing or broken capture")
    with ZipFile(zipped) as db:
        for k in range(1,info["count"]+1):
            t = k*info["tick_ns"]
            def decode(name,cls):
                header = info["frames"][str(t)][name]
                raw = db.read(header["name"])
                msg = deserialize_message(raw,cls)
                assert sha256(raw).hexdigest() == header["sha256"]
                assert stamp_ns(msg.header) == t and msg.header.frame_id == "map"
                return msg
            od = decode("/scout/odom",Odometry)
            ht = decode("/scout/ht",GridMap)
            assert od.child_frame_id == "base_footprint"
            v = od.twist.twist.linear.x
            yield decode_grid(ht),xytheta(od.pose.pose),(1 if v > 0 else -1) if abs(v)>.025 else None


def fork(m, result):
    c = result["original"]
    menu = result["audit"]["routes_scored"]
    direct = next(r for r in menu if r["first"] == c["same_menu"]["rate_end"] and not r["next_goal"])
    first = result["word"]
    second = c["next_word"]
    u,a,origins = samples(m.root,first)
    v,b,more = samples(u,second)
    w,c_ticks,one = samples(m.root,first+second)
    z,d,direct_cells = samples(m.root,direct["first_word"])
    groups = views(m,one|direct_cells)
    split = union(groups,origins)|union(groups,more)
    intact = union(groups,one)
    other = union(groups,direct_cells)
    assert one == origins|more == direct_cells and split == intact == other
    assert a+b == c_ticks+1 and v == w and v[:2] == z[:2]
    return dict(positions=len(one),same_path_gain=len(split),
                separate_stops_ticks=a+b,combined_ticks=c_ticks,direct_ticks=d,
                pair_terminal=v,rate_terminal=z,
                pair_endpoint_union=c["predicted_union"],rate_endpoint_gain=direct["station_gain"])


def diagnose_approx(result):
    menu = result["original"]["same_menu"]
    u,v = menu["approx_end"], menu["approx_next"]
    if v is None:
        return dict(status="no_projected_second_station")
    for r in result["continuation_checks"]:
        if r["start"] == u and r["goal"] == v:
            return dict(status="verified_on_recapture",check=r)
    for r in result["failures"]:
        if r["start"] == u and r["goal"] == v:
            return dict(status="unverified_on_recapture",failure=r)
    return dict(status="not_queried_on_recapture")


def diagnose_geometric(m,result):
    """Test an already ranked geometric word afterwards, never feed it back."""
    table = result["fixed_audit"]
    winner = table["ranking"]["approx_path_ticks"]
    if not winner or not winner["next_goal"]:
        return None
    route = next(row for row in table["routes_scored"] if row["approximate"]
                 and row["first"] == winner["end"] and row["next_goal"] == winner["next_goal"])
    check = m.layer.replay(winner["end"],route["next_word"],audit=True)
    actual = next((row for row in table["routes_scored"] if not row["approximate"]
                   and row["first"] == route["first"] and row["next_goal"] == route["next_goal"]),None)
    failure = next((r for r in result["fixed_failures"] if r["start"] == route["first"]
                    and r["goal"] == route["next_goal"]),None)
    assert bool(actual) != bool(failure)
    return dict(first=route["first"],next_goal=route["next_goal"],
                word=route["next_word"],word_check=check,verified_route=actual,query_failure=failure)


def run(folder, reference, all_rays):
    # Only the current observation and a terminal report for the preceding
    # decision enter decide(). Archived selections are comparison targets only.
    verified = json.loads((folder/"verified.json").read_text())
    if (verified["reference"] != reference.name or verified["first_differences"]
            or not verified["complete_source_acks"] or not verified["sweep_ok"]):
        raise ValueError("capture lacks a matching complete execution prefix")
    engine = Engine(mode="exploration",sim_prior=True)
    previous = None
    original, recaptured = iter(read_nav(reference)),iter(read_nav(folder))
    with (folder/"trajectory.jsonl").open() as reader:
        for i,(msg,pose,gear) in enumerate(paired(folder),1):
            tr = json.loads(next(reader))
            assert tr["stamp_ns"] == msg["ns"] and dist(tr["odom_xyyaw"],pose) < 1.e-7
            if tr["state"] == "reached":
                assert previous is not None and tr["source_version"] == i-1
                assert report(engine.mission,previous,"reached")
                previous = None
            engine.ingest(msg,pose,gear)
            m = engine.mission
            row, old = next(recaptured),next(original)
            assert row["version"] == old["version"] == i and row["stamp_ns"] == msg["ns"]
            for key in ("measured_pose","measured_cells","veto","scored","word","grid_root","target",
                        "status","exploration_candidates","continuation_trials","verified_continuations"):
                assert row[key] == old[key], (i,key,row[key],old[key])
            assert len(m.measured_seen) == row["measured_cells"] and len(m.scores) == row["scored"]
            if i != 1 and tr["state"] != "reached":
                assert row["status"] == "revalidated"
                continue
            result = audit_current(engine,all_rays,keep_decision=True)
            assert result["status"] == "selected"
            winner = json.loads(json.dumps(result["original"]))
            assert winner == row["exploration_choice"] == old["exploration_choice"], (i,winner,row["exploration_choice"])
            assert row["word"] == result["word"] and result["candidate_count"] == row["exploration_candidates"]
            assert row["continuation_trials"] == result["trials"] and row["verified_continuations"] == result["verified"]
            result.update(scene=folder.name,matched_frozen_winner=True,approx_query=diagnose_approx(result))
            result["recapture_sha256"] = verified["archive_sha256"]
            result["geometric_query"] = diagnose_geometric(m,result)
            if i == 62:
                result["fork"] = fork(m,result)
            previous = result.pop("_feedback")
            print(json.dumps(result,allow_nan=False),flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path)
    cli.add_argument("reference",type=Path)
    cli.add_argument("--all-rays",action="store_true")
    args = cli.parse_args()
    run(args.folder,args.reference,args.all_rays)
