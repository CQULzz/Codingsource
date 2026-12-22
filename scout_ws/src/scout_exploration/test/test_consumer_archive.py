"""Tiny real observation prefixes in temporary files. No trial or terminal receipt is inferred."""
from copy import deepcopy
from hashlib import sha256
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
from shutil import copyfile
from zipfile import ZipFile, ZIP_DEFLATED

import pytest

from consumer_archive import audit_consumer
from test_tunnel_observations import FROZEN, inputs
from tunnel_observations import HT, ODOM, TICK, audit_observations, digest, payload


def _save(path, data):
    path.write_text(json.dumps(data, separators=(",", ":"), allow_nan=False))
    return digest(path)


@pytest.fixture(scope="module")
def original(tmp_path_factory):
    """Use the actual v3 writer and verifier as producers, never as the scorer."""
    root = tmp_path_factory.mktemp("two_joins")
    track = inputs(FROZEN)[:2]
    base = Path(__file__).resolve().parents[3]
    source = base / "instrumentation/planner_sink.py"
    if not source.is_file():
        source = base / "evidence/sim/capture_v3_1/planner_sink.py"
    spec = spec_from_file_location("test_v3_sink", source)
    sink = module_from_spec(spec)
    spec.loader.exec_module(sink)
    old = json.loads(FROZEN.read_bytes())["frames"]
    writer = sink.PlannerSink(root, len(track))
    side = root / "rejection_cdr.zip"
    frames = {}
    with ZipFile(FROZEN.with_suffix(".zip")) as z, ZipFile(side, "w", ZIP_DEFLATED, compresslevel=1) as out:
        for v in (1, 2):
            stamp = v*TICK
            packet = {k: payload(z, old[str(stamp)][k]) for k in (HT, ODOM)}
            writer.push(stamp, packet[HT], packet[ODOM])
            # A different subscriber sees odom first and other topics interleaved.
            frame = frames[str(stamp)] = {}
            for i, topic in enumerate((ODOM, HT)):
                name = f"{stamp}/{topic.rsplit('/', 1)[1]}.cdr"
                out.writestr(name, packet[topic])
                frame[topic] = dict(name=name, bytes=len(packet[topic]), topic=topic, stamp_ns=stamp,
                                    seq=7*(v-1)+1+2*i, received_ns=stamp+i,
                                    sha256=sha256(packet[topic]).hexdigest())
    writer.finish()
    meta = dict(tick_ns=TICK, complete=True, ready=True, error=None, errors=[], loss=[], invalid_packets=0,
                count=2, continuous_pairs=2, total_pairs=2, expected_count=2, paired_frames=2,
                received=14, written=14, missing_ns={HT: [], ODOM: []}, counts={HT: 2, ODOM: 2},
                compressed_bytes=side.stat().st_size, sha256=digest(side), frames=frames)
    _save(side.with_suffix(".json"), meta)
    ht = audit_observations(side.with_suffix(".json"), side, track, intervals=1)
    seal = dict(complete=True, files={side.name: ht["archive_sha256"], "rejection_cdr.json": ht["index_sha256"]},
                consumer=sink.verify_consumer(root, 2, frames))
    return root, track, ht, seal


@pytest.fixture
def case(original, tmp_path):
    root, track, ht, seal = original
    for path in root.iterdir():
        copyfile(path, tmp_path / path.name)
    return tmp_path, deepcopy(track), deepcopy(ht), deepcopy(seal)


def test_matches_real_supervisor_summary_and_distinct_receiver_order(case):
    root, track, ht, seal = case
    result = audit_consumer(*case)
    assert all(result[k] == v for k, v in seal["consumer"].items())
    assert result["matched_receiver_packets"] == 4 and result["decoded_pairs"] == 2
    assert result["last_measured_cells"] == ht["cell_counts"][-1]
    assert result["receiver_files"] == seal["files"]
    assert result["files"]["consumer_cdr.zip"] != ht["archive_sha256"]
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize("defect", ["order", "missing", "seq", "join", "stamp", "type", "topic",
                                    "deadline", "timing_gap", "schema", "count", "stored", "overflow", "capacity", "negative_timing"])
def test_invalid_consumer_even_with_updated_index_hash(case, defect):
    root, _, _, seal = case
    path = root / "consumer_cdr.json"
    d = json.loads(path.read_bytes())
    frames = d["frames"]
    entry = frames[str(TICK)][HT]
    if defect == "order":
        d["frames"] = dict(reversed(list(frames.items())))
    elif defect == "missing":
        del frames[str(2*TICK)][HT]
    elif defect == "seq":
        entry["seq"] += 1
    elif defect == "join":
        entry["received_ns"] += 1
    elif defect == "stamp":
        entry["stamp_ns"] = 2*TICK
    elif defect == "type":
        entry["seq"] = True
    elif defect == "topic":
        entry["topic"] = ODOM
    elif defect == "negative_timing":
        d["timing"]["enqueue_ns"][str(TICK)] = -1
    elif defect == "deadline":
        d["timing"]["enqueue_ns"][str(TICK)] = d["limits"]["max_enqueue_ns"] + 1
    elif defect == "timing_gap":
        del d["timing"]["start_to_dequeue_ns"][str(TICK)]
    elif defect == "schema":
        d["source"] = "receiver"
    elif defect == "capacity":
        d["limits"]["capacity"] += 1
    elif defect == "count":
        d["accepted_pairs"] -= 1
    elif defect == "stored":
        d["stored_payload"] += 1
    else:
        d["error"] = "queue full"
    seal["consumer"]["files"][path.name] = _save(path, d)
    with pytest.raises(ValueError):
        audit_consumer(*case)


@pytest.mark.parametrize("defect", ["seal", "match", "digest", "latency", "passive", "decoded",
                                    "receiver_gap", "replaced_receiver", "replaced_consumer", "pose"])
def test_no_fallback_or_stale_audit(case, defect):
    root, track, ht, seal = case
    if defect == "seal":
        del seal["consumer"]
    elif defect == "match":
        seal["consumer"]["matched_receiver_packets"] = 3
    elif defect == "digest":
        seal["consumer"]["files"]["consumer_cdr.zip"] = "0"*64
    elif defect == "latency":
        seal["consumer"]["max_queue_ns"] += 1
    elif defect == "passive":
        seal["files"]["rejection_cdr.json"] = "0"*64
    elif defect == "decoded":
        ht["cell_counts"][0] += 1
    elif defect == "receiver_gap":
        ht["complete"] = False
        ht["missing_cdr_versions"] = [2]
    elif defect == "pose":
        track[-1]["z"] += .1
    else:
        filename = "consumer_cdr.zip" if defect == "replaced_consumer" else "rejection_cdr.zip"
        with (root / filename).open("ab") as archive:
            archive.write(b"changed after close")
    with pytest.raises(ValueError):
        audit_consumer(*case)


def test_different_raw_odom_despite_equal_decoded_pose_and_coverage(case):
    root, track, ht, seal = case
    side = root / "rejection_cdr.zip"
    meta = json.loads(side.with_suffix(".json").read_bytes())
    entry = meta["frames"][str(2*TICK)][ODOM]
    with ZipFile(side) as archive:
        packets = {name: archive.read(name) for name in archive.namelist()}
    # A one-bit corruption outside the decoded pose, only in a temporary copy.
    data = packets[entry["name"]]
    changed = packets[entry["name"]] = data[:-1] + bytes([data[-1] ^ 1])
    entry["sha256"] = sha256(changed).hexdigest()
    with ZipFile(side, "w", ZIP_DEFLATED, compresslevel=1) as archive:
        for name, data in packets.items():
            archive.writestr(name, data)
    meta.update(sha256=digest(side), compressed_bytes=side.stat().st_size)
    seal["files"]["rejection_cdr.json"] = _save(side.with_suffix(".json"), meta)
    seal["files"][side.name] = meta["sha256"]
    new = audit_observations(side.with_suffix(".json"), side, track, intervals=1)
    assert new["complete"] and new["cell_counts"] == ht["cell_counts"]
    with pytest.raises(ValueError, match="different packet"):
        audit_consumer(root, track, new, seal)

@pytest.mark.parametrize("key,cap", [("enqueue_ns","max_enqueue_ns"), ("start_to_dequeue_ns","max_queue_ns")])
def test_complete_pair_survives_a_wall_clock_warning(case,key,cap):
    folder, _, _, seal = case
    index = folder / "consumer_cdr.json"
    data = json.loads(index.read_bytes())
    high = data["limits"][cap] + 1
    data["timing"][key][str(TICK)] = high
    data["timing_warning_versions"][key] = [int(k)//TICK for k,t in data["timing"][key].items()
                                             if t > data["limits"][cap]]
    seal["consumer"][cap] = max(data["timing"][key].values())
    seal["consumer"]["files"][index.name] = _save(index, data)
    result = audit_consumer(*case)
    assert result["complete"] and result[cap] >= high
    assert 1 in result["timing_warning_versions"][key]
