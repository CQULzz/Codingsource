"""Replay HT/odom on two independent engines. No ROS traffic or control."""
import argparse
from collections import Counter
from importlib import util
from itertools import islice
import json
from pathlib import Path
import sys
from time import perf_counter

import numpy as np

from scout_navigation.audit import load_packet
from scout_navigation.engine import Engine


def reference_engine(directory):
    """Import a separately extracted, trusted checkout under its own package name."""
    name = "_scout_reference"
    spec = util.spec_from_file_location(name, directory / "__init__.py")
    module = util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    from _scout_reference.engine import Engine as Original
    return Original


def stream(source, directory):
    if source == "npz":
        for path in sorted(directory.glob("frame_*.npz")):
            yield (*load_packet(path), None)
        return

    from audit_gazebo import GridMap, Odometry, deserialize_message, inputs
    from scout_navigation.messages import decode_grid, stamp_ns, xytheta

    def recording():
        for path in sorted(p for p in directory.iterdir() if p.is_dir() and p.name.isdigit()):
            yield {cls: deserialize_message((path / filename).read_bytes(), cls)
                   for cls, filename in ((GridMap, "ht.cdr"), (Odometry, "odom.cdr"))}

    pairs = inputs(directory) if source == "sim" else recording()
    for pair in pairs:
        od, grid = pair[Odometry], pair[GridMap]
        if stamp_ns(od.header) != stamp_ns(grid.header):
            raise ValueError("grid and odometry timestamps differ")
        v = od.twist.twist.linear.x
        gear = (1 if v > 0 else -1) if abs(v) > .025 else None
        yield decode_grid(grid), xytheta(od.pose.pose), gear


def compare(a, b, rows, frame):
    def require(same, key):
        if not same:
            raise ValueError(f"frame {frame} differs in {key}")

    if rows[0] != rows[1]:
        keys = rows[0].keys() | rows[1].keys()
        require(False, sorted(k for k in keys if rows[0].get(k) != rows[1].get(k)))
    for key in ("path", "word", "hubs", "target", "bridge", "why"):
        require(getattr(a, key) == getattr(b, key), key)
    require(list(a.graph.sites.items()) == list(b.graph.sites.items()), "sites")
    for key in ("previous", "throats", "feedback", "edges", "unvisited",
                "bins", "neighbors", "solution"):
        require(getattr(a.graph, key) == getattr(b.graph, key), key)
    require(a.mission.low == b.mission.low, "latched scores")
    require(a.mission.layer.cache == b.mission.layer.cache, "motion checks")
    require(a.driven_tiles.keys() == b.driven_tiles.keys(), "driven tile keys")
    for key, tile in a.driven_tiles.items():
        require(np.array_equal(tile, b.driven_tiles[key]), "driven footprint")


def run(args):
    engines = [cls(args.goal, sim_prior=args.source == "sim")
               for cls in (reference_engine(args.reference), Engine)]
    times, statuses = [], Counter()
    for i, packet in enumerate(islice(stream(args.source, args.directory), args.frames)):
        rows, elapsed = [None, None], [None, None]
        for j in (i % 2, 1 - i % 2):
            e = engines[j]
            start = perf_counter()
            e.ingest(*packet)
            row = e.plan()
            total = 1000 * (perf_counter() - start)
            elapsed[j] = [row.pop("map_ms"), row.pop("planner_ms"), total]
            rows[j] = row
        compare(*engines, rows, i+1)
        times.append(elapsed)
        statuses[row["status"]] += 1
        print(json.dumps(dict(frame=i+1, ns=int(packet[0]["ns"]),
                              status=row["status"], ms=elapsed)), flush=True)
    if len(times) != args.frames:
        raise ValueError(f"read {len(times)} of {args.frames} frames")
    t = np.asarray(times[3:])
    print(json.dumps(dict(source=args.source, matched=len(times), counts=statuses,
                          order=["reference", "current"], columns_ms=["map", "plan", "total"],
                          warmup=3, median=np.median(t, axis=0).round(3).tolist(),
                          mean=t.mean(axis=0).round(3).tolist(),
                          p95=np.percentile(t, 95, axis=0).round(3).tolist())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", choices=("npz", "cdr", "sim"))
    parser.add_argument("directory", type=Path)
    parser.add_argument("--reference", type=Path, required=True,
                        help="trusted reference package directory containing engine.py")
    parser.add_argument("--frames", type=int, required=True)
    parser.add_argument("--goal", default="auto")
    config = parser.parse_args()
    if config.frames < 4:
        parser.error("need at least four frames with three warm-up frames")
    run(config)
