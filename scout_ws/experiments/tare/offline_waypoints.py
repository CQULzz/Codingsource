"""Stream the existing TARE receipts and archived Scout HT, one observation at a time."""
from argparse import ArgumentParser
from collections import Counter
from contextlib import closing
from hashlib import sha256
from math import dist
from pathlib import Path
import json

import numpy as np
from scout_navigation.engine import Engine
from scout_navigation.audit import load_packet
from scout_perception import bag
from waypoint_adapter import GROUP_TOPICS, WaypointAdapter, require

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT/"evidence/tare"
HT = ROOT/"evidence/perception/registered"
RAW = Path("/mnt/data/lzz/Scout_project/home/lzz/rosbag2_2026_09_01-16_40_20")
BOUNDARY = 15
END = 21


def registered_hash(cloud, lidar):
    xyz = bag.xyz(cloud)
    field, = [f for f in cloud.fields if f.name == "intensity" and f.datatype == 7]
    values = np.ndarray((cloud.height,cloud.width), dtype=">f4" if cloud.is_bigendian else "<f4",
                        buffer=cloud.data, offset=field.offset, strides=(cloud.row_step,cloud.point_step)).ravel()
    keep = np.isfinite(xyz).all(axis=1) & np.isfinite(values)
    world = xyz[keep] @ lidar[:3,:3].T + lidar[:3,3]
    points = np.ascontiguousarray(np.column_stack((world,values[keep])),dtype="<f4")
    return sha256(points.tobytes()).hexdigest()


def advance(adapter, stream, recorded=None):
    i = adapter.frame+1
    scan,base,lidar,origin,span = next(stream)
    stamp = bag.time_ns(scan)
    path = HT/f"frame_{i:04d}.npz"
    packet, pose = load_packet(path)
    with np.load(path,allow_pickle=False) as src:
        transform_error = float(max(np.max(abs(src["base"]-base)),np.max(abs(src["lidar"]-lidar))))
        require(stamp == int(packet["ns"]) and tuple(src["pose_ns"]) == span
                and transform_error <= 1.e-12
                and np.array_equal(src["enu_origin"],origin), "registration differs from archived HT")
    raw_hash = sha256(scan.data).hexdigest()
    reg_hash = registered_hash(scan,lidar)
    if recorded is not None:
        require(recorded["index"] == i and recorded["stamp_ns"] == stamp and recorded["bracket_ns"] == list(span)
                and recorded["raw_sha256"] == raw_hash and recorded["registered_sha256"] == reg_hash
                and dist(recorded["base_xyz"],base[:3,3]) < 1.e-9
                and dist(recorded["lidar_xyz"],lidar[:3,3]) < 1.e-9
                and np.array_equal(recorded["origin"],origin), "different TARE input prefix")
    row = adapter.ingest(packet,pose,base,lidar)
    return dict(event="map",scope="recorded" if recorded else "no_more_tare",
                raw_sha256=raw_hash,registered_sha256=reg_hash,bracket_ns=span,transform_error=transform_error,
                ht_sha256=sha256(path.read_bytes()).hexdigest(), **row)


def replay(label, include_tail=True):
    folder = EVIDENCE/label
    require(label in ("upstream15","real15"),"only the two stored unmodified-TARE runs")
    config = json.loads((folder/"inputs.json").read_text())
    require(config["binaries"]["native"] == "e67be3d644a3b09a203b17ff81647adb1bf64c096463b5158af4d6dba81ccb73"
            and config["bag"] == str(RAW), "wrong executable or recording")
    adapter = WaypointAdapter(Engine(mode="navigation",sim_prior=False))
    with closing(bag.frames(RAW)) as stream, (folder/"observations.jsonl").open() as records:
        for line in records:
            event = json.loads(line)
            if event["topic"] == "input":
                require(adapter.frame < BOUNDARY, "unexpected extra TARE scan")
                yield advance(adapter,stream,event)
            elif event["topic"] in GROUP_TOPICS:
                receipt = adapter.receive(event)
                if receipt:
                    yield receipt
            elif event["topic"] in ("terrain_map","terrain_map_ext"):
                require(event["prefix_frames"] == adapter.frame and abs(event["stamp_ns"]-adapter.ns) <= 512,
                        "terrain association")
            else:
                raise ValueError("unknown log topic")
        require(adapter.frame == adapter.latest_group == BOUNDARY and adapter.startup is not None
                and not adapter.pending, "incomplete recorded prefix")
        if include_tail:
            while adapter.frame < END:
                yield advance(adapter,stream)


def subset(rows):
    plans = [r for r in rows if r["navigation"]]
    return dict(frames=[rows[0]["frame"],rows[-1]["frame"]], count=len(rows),
                ingress_accepted=sum(r["ingress"] for r in rows),
                attempted=len(plans), verified=sum(r["outcome"]=="verified" for r in rows),
                waits=sum(r["outcome"]=="waiting" for r in rows),
                reasons=dict(Counter(r["ingress_why"][0] for r in rows if r["ingress_why"])),
                planning_status=dict(Counter(r["navigation"]["status"] for r in plans)),
                actions=dict(Counter(r["action"] for r in rows)),
                first_verified=next((r["frame"] for r in plans if r["outcome"]=="verified"),None),
                last_measured_cells=rows[-1]["measured_cells"])


def summarize(events):
    rows = [r for r in events if r["event"] == "map"]
    hints = [r for r in events if r["event"] == "latched"]
    require([r["source_frame"] for r in hints] == [5,10,15], "missing computation group")
    summary = dict(startup_excluded=events[0],hints=hints,
                   recorded=subset(rows[:BOUNDARY]),motion_issued=False)
    if len(rows)>BOUNDARY:
        summary["no_more_tare"] = subset(rows[BOUNDARY:])
    return summary


if __name__ == "__main__":
    cli = ArgumentParser(description=__doc__)
    cli.add_argument("label",choices=["upstream15","real15"])
    cli.add_argument("--recorded-only",action="store_true")
    args = cli.parse_args()
    events = []
    for event in replay(args.label,not args.recorded_only):
        events.append(event)
        print(json.dumps(event,allow_nan=False),flush=True)
    print(json.dumps(dict(event="summary",label=args.label,**summarize(events)),allow_nan=False))
