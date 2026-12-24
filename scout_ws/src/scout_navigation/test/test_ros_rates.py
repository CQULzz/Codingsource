"""Regression checks for wall-clock rates and complete replay accounting."""
import json

import pytest

from compare_ros_rates import frequency, read


def write_replay(folder, defect=None):
    events = []
    log = []
    for i in range(1, 7):
        ns = i * 100_000_000
        wall = (100+i) * 1_000_000_000
        nav = dict(version=i, stamp_ns=ns, target=None if i < 4 else [0, 0, 0],
                   map_ms=15., planner_ms=5.)
        events.append(dict(topic="navigation_status", result=nav, received_ns=wall))
        for name in ("points", "ht", "odom", "elevation", "untraversed", "path",
                     "global_path", "roadmap", "exploration_targets", "goal"):
            if name == "goal" and nav["target"] is None:
                continue
            if defect == "missing" and name == "points" and i == 2:
                continue
            row = dict(topic=name, received_ns=wall)
            if name not in ("roadmap", "exploration_targets"):
                row["stamp_ns"] = ns
            events.append(row)
            if defect == "duplicate" and name == "points" and i == 6:
                events.append(row)
        prefix = f"[INFO] [{100+i}.000000000] [scout_perception]: "
        diag = dict(frame=i, ns=ns, pipeline_ms=50., map_ms=15., ht_ms=25.,
                    process_publish_ms=60., cupy_pool_bytes=100 if i == 1 else 30)
        ack = dict(frame=i, ack_ns=ns, process_to_ack_ms=100.)
        if defect == "ack" and i == 3:
            ack["ack_ns"] += 1
        if defect == "diagnostic" and i == 4:
            diag["frame"] = 3
        log.extend(prefix+json.dumps(d) for d in (diag, ack))
    (folder / "replay.jsonl").write_text("".join(json.dumps(e)+"\n" for e in events))
    (folder / "replay.log").write_text("\n".join(log))


def test_report_distinguishes_throughput_and_latency(tmp_path):
    write_replay(tmp_path)
    report, data = read(tmp_path, "replay", 6, True, True)
    assert report["ack_hz"] == report["navigation_hz"] == 1.
    assert report["process_to_ack_ms"]["median"] == 100.
    assert report["peak_bytes"]["cupy_pool_bytes"] == 100
    assert len(data["points"]) == 6 and len(data["goal"]) == 3
    parts = report["mean_latency_breakdown"]
    assert parts["remainder"]["ms"] == 20.
    assert sum(row["percent"] for row in parts.values()) == pytest.approx(100.)
    with pytest.raises(ValueError, match="unexpected number"):
        read(tmp_path, "replay", 5, True, True)


@pytest.mark.parametrize("defect", ["missing", "duplicate", "diagnostic", "ack"])
def test_strict_audit_rejects_incomplete_inputs(tmp_path, defect):
    write_replay(tmp_path, defect)
    with pytest.raises(ValueError, match="points|diagnostics|acknowledgement"):
        read(tmp_path, "replay", 6, True, True)


def test_non_increasing_wall_clock():
    with pytest.raises(ValueError, match="non-increasing"):
        frequency([1, 2, 3, 4, 4, 5])


def write_simulation(folder, defect=None):
    write_replay(folder)
    records = list(map(json.loads, (folder / "replay.jsonl").read_text().splitlines()))
    pose_dir = folder / "exploration-sim"
    pose_dir.mkdir()
    poses = []
    wall = 0
    for i, ms in enumerate((0, 900, 900, 900, 150, 80, 120), 1):
        wall += ms*1_000_000
        poses.append(dict(stamp_ns=i*100_000_000, wall_ns=wall, source_version=i-1,
                          nav_ack_ns=(i-1)*100_000_000))
    if defect == "clock":
        poses[-1]["wall_ns"] = poses[-2]["wall_ns"]
    if defect == "sim":
        poses[-1]["stamp_ns"] = poses[-2]["stamp_ns"]
    if defect == "receipt":
        poses[-1]["nav_ack_ns"] -= 1
    for event in records:
        if event["topic"] == "navigation_status":
            row = event["result"]
            row["handoff"] = dict(phase="exploration" if row["version"] < 5 else "return_home")
    (folder / "exploration.jsonl").write_text("".join(json.dumps(e)+"\n" for e in records))
    (folder / "replay.log").rename(folder / "exploration.log")
    (pose_dir / "trajectory.jsonl").write_text("".join(json.dumps(p)+"\n" for p in poses))


def test_phase_uses_authorizing_frame_and_final_uncontrolled_readback(tmp_path):
    write_simulation(tmp_path)
    report, observed = read(tmp_path, "exploration", 6, True)
    assert len(observed["entity"]) == 7
    timing = report["simulation"]
    periods, phases = timing["overall"], timing["phases"]
    assert periods["entity_hz"] == pytest.approx(report["entity_hz"])
    assert periods["entity_hz"] == pytest.approx(3/.35)
    assert periods["intervals"] == 3 and periods["within_sim_step"] == 1
    assert periods["real_time_factor"] == pytest.approx(300/350)
    assert phases["exploration"]["intervals"] == 1
    assert phases["exploration"]["step_ms"]["mean"] == 150
    home = phases["return_home"]
    assert (home["first_version"], home["last_version"]) == (5, 6)
    assert home["entity_hz"] == 10
    assert home["mean_period_breakdown"]["remainder"]["ms"] == 20
    assert sum(v["percent"] for v in home["mean_period_breakdown"].values()) == pytest.approx(100.)


@pytest.mark.parametrize("defect", ["clock", "sim", "receipt"])
def test_control_window_needs_monotonic_readbacks_and_receipts(tmp_path, defect):
    write_simulation(tmp_path, defect)
    with pytest.raises(ValueError, match="non-increasing|receipt"):
        read(tmp_path, "exploration", 6, True)


def host_logs(folder, defect=None):
    write_simulation(folder)
    path = folder / "exploration.log"
    pose_path = folder / "exploration-sim" / "trajectory.jsonl"
    poses = list(map(json.loads, pose_path.read_text().splitlines()))
    log = []

    def entry(node, ns, payload):
        s, part = divmod(ns, 1_000_000_000)
        return f"[INFO] [{s}.{part:09d}] [{node}]: {payload}"

    for i, (a, b) in enumerate(zip(poses, poses[1:]), 1):
        start, stamp = a["wall_ns"], a["stamp_ns"]
        # 60 ms perception + 20 ms navigation. Split all spare time
        # between incoming transport, output work, and the next readback.
        spare = b["wall_ns"] - start - 80_000_000
        sensor = start + 60_000_000 + spare//5
        planner = sensor + 20_000_000 + spare//5
        diag = dict(frame=i, ns=stamp, pipeline_ms=50., map_ms=15., ht_ms=25.,
                    process_publish_ms=60.)
        log.append(entry("scout_perception", sensor, json.dumps(diag)))
        if defect == "missing" and i == 1:
            continue
        if defect == "clock" and i == 4:
            planner = b["wall_ns"] + 1
        if defect == "overlap" and i == 4:
            planner = sensor + 1
        if defect == "stamp" and i == 4:
            stamp += 1
        message = f"v{i} t={stamp} revalidated, 8 hubs, 10 poses, 15+5 ms"
        log.append(entry("scout_planner", planner, message))
    if defect == "duplicate":
        log.append(log[-1])
    if defect == "sensor":
        log.append(log[-2])
    if defect == "tail":
        diag.update(frame=7, ns=poses[-1]["stamp_ns"])
        log.append(entry("scout_perception", poses[-1]["wall_ns"]+60_000_000, json.dumps(diag)))
    path.write_text("\n".join(log))


@pytest.mark.parametrize("case", [None, "tail"])
def test_optional_host_estimates_account_for_remainder(tmp_path, case):
    host_logs(tmp_path, case)
    report, _ = read(tmp_path, "exploration", 6, host_timing=True)
    phases = report["simulation"]["phases"]
    for block in [report["simulation"]["overall"], *phases.values()]:
        pieces = block["estimated_remainder"]
        for key in ("ms", "percent"):
            assert sum(r[key] for r in pieces.values()) == pytest.approx(
                block["mean_period_breakdown"]["remainder"][key])
        peak = block["slowest_interval"]
        assert peak["step_ms"] == block["step_ms"]["max"]
        assert peak["step_ms"] == pytest.approx(
            peak["perception_with_io_ms"] + peak["navigation_map_ms"] + peak["planner_ms"] +
            sum(peak["estimated_remainder_ms"].values()))
    assert report["simulation"]["overall"]["slowest_interval"]["version"] == 4
    assert phases["return_home"]["slowest_interval"]["version"] == 6
    assert phases["exploration"]["estimated_remainder"]["readback_to_perception"]["ms"] == 14.
    assert phases["return_home"]["estimated_remainder"]["planner_log_to_next_readback"]["ms"] == 12.
    with pytest.raises(ValueError, match="synchronous simulation"):
        read(tmp_path, "replay", 6, host_timing=True)


@pytest.mark.parametrize("defect", ["stamp", "clock", "overlap", "duplicate", "missing", "sensor"])
def test_host_estimates_reject_bad_or_unpaired_log_clocks(tmp_path, defect):
    host_logs(tmp_path, defect)
    with pytest.raises(ValueError, match="host"):
        read(tmp_path, "exploration", 6, host_timing=True)
