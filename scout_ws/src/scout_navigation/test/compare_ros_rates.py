"""Measure one Scout run or compare two runs over the same completed control window."""
import argparse
import json
from pathlib import Path
import re

import numpy as np


def without_times(value):
    if isinstance(value, dict):
        return {k: without_times(v) for k, v in value.items()
                if k not in ("map_ms", "planner_ms", "scoring_ms", "wall_ns")}
    if isinstance(value, list):
        return [without_times(v) for v in value]
    return value


def frequency(times):
    stamps = times[3:]  # the first three observations still count for equivalence
    if any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError("non-increasing wall clock")
    return (len(stamps)-1) * 1.e9 / (stamps[-1]-stamps[0])


def latency(values):
    return dict(zip(("median", "mean", "p95", "max"),
                    map(float, (np.median(values), np.mean(values),
                                np.percentile(values, 95), max(values)))))


def mean_breakdown(report, *, period_ms=None):
    """Account for one scan's elapsed latency. Overlapped scans cannot be summed for throughput."""
    p, n = report["perception"], report["navigation"]
    total = report["process_to_ack_ms"]["mean"] if period_ms is None else period_ms
    parts = dict(
        elevation_and_context=p["map_ms"]["mean"],
        ht8=p["ht_ms"]["mean"],
        rest_of_pipeline=p["pipeline_ms"]["mean"]-p["map_ms"]["mean"]-p["ht_ms"]["mean"],
        input_publish_and_wait=p["process_publish_ms"]["mean"]-p["pipeline_ms"]["mean"],
        navigation_map=n["map_ms"]["mean"],
        planning=n["planner_ms"]["mean"],
    )
    # The uninstrumented remainder also includes DDS, joining and ROS output.
    parts["remainder"] = total - sum(parts.values())
    return {k: dict(ms=v, percent=100*v/total) for k, v in parts.items()}


def timed_modules(metrics, rows):
    return dict(
        perception={k: latency([r[k] for r in metrics])
                    for k in ("map_ms", "ht_ms", "pipeline_ms", "process_publish_ms")},
        navigation={k: latency([r[k] for r in rows]) for k in ("map_ms", "planner_ms")},
    )


def simulation_periods(poses, rows, metrics):
    """Attribute one readback interval to the result authorizing its motion.

    Version k determines the step from pose k to pose k+1. The last pose
    closes that interval even when no later navigation result was published.
    """
    if len(poses) != len(rows)+1 or len(metrics) != len(rows) or len(rows) <= 3:
        raise ValueError("incomplete simulation timing window")
    phases = {}
    wall, sim = [], []
    for i, (a, b, row) in enumerate(zip(poses, poses[1:], rows)):
        wall.append((b["wall_ns"]-a["wall_ns"])/1.e6)
        sim.append((b["stamp_ns"]-a["stamp_ns"])/1.e6)
        if wall[-1] <= 0 or sim[-1] <= 0:
            raise ValueError("non-increasing entity or simulation clock")
        if i >= 3:
            phase = (row.get("handoff") or {}).get("phase", "unclassified")
            phases.setdefault(phase, []).append(i)

    def summarize(ids):
        durations = [wall[i] for i in ids]
        elapsed = sum(durations)
        modules = timed_modules([metrics[i] for i in ids], [rows[i] for i in ids])
        return dict(intervals=len(ids), first_version=ids[0]+1, last_version=ids[-1]+1,
                    wall_s=elapsed/1000., entity_hz=len(ids)*1000./elapsed,
                    real_time_factor=sum(sim[i] for i in ids)/elapsed,
                    within_sim_step=sum(wall[i] <= sim[i] for i in ids),
                    step_ms=latency(durations),
                    mean_period_breakdown=mean_breakdown(modules, period_ms=elapsed/len(ids)))

    return dict(overall=summarize(range(3, len(rows))),
                phases={phase: summarize(ids) for phase, ids in phases.items()})


def details(directory, mode, rows, report, evidence, complete=False):
    """Audit complete topic summaries and per-frame kernel and host timing logs."""
    with (directory / (mode + ".jsonl")).open() as stream:
        records = list(map(json.loads, stream))
    stamps = [r["stamp_ns"] for r in rows]
    for topic in ("odom", "points", "elevation", "ht", "untraversed",
                  "path", "global_path", "roadmap", "exploration_targets", "goal"):
        selected = [r for r in records if r["topic"] == topic]
        # Markers have no timestamp in the audit format. Compare their received
        # sequence separately. Goals are absent before the first target is set.
        if topic == "goal":
            expected = [r["stamp_ns"] for r in rows if r["target"] is not None]
        else:
            expected = stamps
        if not complete:
            selected = selected[:len(expected)]
        if len(selected) != len(expected) or (
                topic not in ("roadmap", "exploration_targets") and
                [r["stamp_ns"] for r in selected] != expected):
            raise ValueError("incomplete or misaligned " + topic)
        evidence[topic] = [{k: v for k, v in r.items() if k != "received_ns"} for r in selected]
    metrics = []
    with (directory / (mode + ".log")).open() as stream:
        for line in stream:
            if "[scout_perception]: {" in line and '"pipeline_ms"' in line:
                metrics.append(json.loads(line.split("[scout_perception]: ", 1)[1]))
    if not complete:
        metrics = metrics[:len(rows)]
    if [(r["frame"], r["ns"]) for r in metrics] != list(enumerate(stamps, 1)):
        raise ValueError("missing or misaligned perception diagnostics")
    evidence["perception"] = [{k: v for k, v in r.items() if not k.endswith(("_ms", "_bytes"))}
                              for r in metrics]
    report.update(timed_modules(metrics[3:], rows[3:]))
    report["peak_bytes"] = {k: max(r[k] for r in metrics)
                            for k in ("cupy_pool_bytes", "torch_peak_bytes", "torch_reserved_bytes")
                            if all(k in r for r in metrics)}
    if mode == "replay":
        report["mean_latency_breakdown"] = mean_breakdown(report)
    return metrics


def read(directory, mode, count, check_topics=False, complete=False):
    with (directory / (mode + ".jsonl")).open() as stream:
        events = [r for r in map(json.loads, stream) if r["topic"] == "navigation_status"]
    if complete and len(events) != count:
        raise ValueError("unexpected number of navigation results")
    rows = [r["result"] for r in events[:count]]
    if len(rows) != count or [r["version"] for r in rows] != list(range(1, count+1)):
        raise ValueError("incomplete navigation window")
    report = dict(navigation_hz=frequency([r["received_ns"] for r in events[:count]]),
                  navigation_ms=latency([r["map_ms"]+r["planner_ms"] for r in rows[3:]]))
    evidence = {"navigation": without_times(rows)}
    if mode == "replay":
        pattern = re.compile(r"\[INFO\] \[(\d+)\.(\d{9})\] \[scout_perception\]: (\{.*\})")
        ack = []
        with (directory / "replay.log").open() as stream:
            for line in stream:
                match = pattern.search(line)
                if match:
                    message = json.loads(match[3])
                    if "process_to_ack_ms" in message:
                        ack.append((int(match[1]+match[2]), message))
        if not complete:
            ack = ack[:count]
        if [(a["frame"], a["ack_ns"]) for _, a in ack] != [
                (r["version"], r["stamp_ns"]) for r in rows]:
            raise ValueError("missing or mismatched acknowledgement")
        report.update(ack_hz=frequency([t for t, _ in ack]),
                      process_to_ack_ms=latency([a["process_to_ack_ms"] for _, a in ack[3:]]))
    else:
        with (directory / "exploration-sim" / "trajectory.jsonl").open() as stream:
            poses = list(map(json.loads, stream))[:count+1]
        if len(poses) != count+1:
            raise ValueError("missing entity readback")
        for pose, result, following in zip(poses, rows, poses[1:]):
            if (pose["stamp_ns"] != result["stamp_ns"] or
                    following["source_version"] != result["version"] or
                    following["nav_ack_ns"] != result["stamp_ns"]):
                raise ValueError("control receipt does not match the preceding observation")
        report["entity_hz"] = frequency([r["wall_ns"] for r in poses])
        evidence["entity"] = without_times(poses)
    if check_topics:
        metrics = details(directory, mode, rows, report, evidence, complete)
        if mode == "exploration":
            report["simulation"] = simulation_periods(poses, rows, metrics)
    return report, evidence


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=("replay", "exploration"))
    p.add_argument("before", type=Path)
    p.add_argument("after", type=Path, nargs="?", help="omit for a single-run timing report")
    p.add_argument("--frames", required=True, type=int, help="common navigation version count")
    p.add_argument("--check-topics", action="store_true",
                   help="also check all per-frame audit summaries and perception diagnostics")
    p.add_argument("--complete-replay", action="store_true",
                   help="require exactly this many replay results and check complete topic counts")
    args = p.parse_args()
    if args.complete_replay:
        if args.mode != "replay":
            p.error("--complete-replay is for bag replay only")
        args.check_topics = True
    if args.frames < 5:
        p.error("need at least two samples after three warm-up frames")
    before, reference = read(args.before, args.mode, args.frames, args.check_topics, args.complete_replay)
    if args.after is None:
        print(json.dumps(dict(frames=args.frames, mode=args.mode, warmup=3,
                              observed={k: len(v) for k, v in reference.items()},
                              report=before), indent=2))
        raise SystemExit(0)
    after, candidate = read(args.after, args.mode, args.frames, args.check_topics, args.complete_replay)
    for name, values in reference.items():
        if len(values) != len(candidate[name]):
            raise ValueError(f"{name} count differs")
        for i, (a, b) in enumerate(zip(values, candidate[name]), 1):
            if a != b:
                raise ValueError(f"{name} differs at frame {i}")
    print(json.dumps(dict(frames=args.frames, mode=args.mode, warmup=3,
                          matched={k: len(v) for k, v in reference.items()},
                          before=before, after=after), indent=2))
