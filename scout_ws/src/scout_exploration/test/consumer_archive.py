"""Independent v3 planner-input audit. Read-only, with no ROS or recorder imports."""
from hashlib import sha256
import json
from pathlib import Path
from zipfile import ZipFile

if __package__:
    from .tunnel_observations import HT, ODOM, TICK, audit_observations, digest, require, unique
else:
    from tunnel_observations import HT, ODOM, TICK, audit_observations, digest, require, unique


TOPICS = (HT, ODOM)
SIZES = {HT: 3_718_472, ODOM: 724}


def _index(folder, stem):
    raw = (folder / (stem + ".json")).read_bytes()
    return json.loads(raw, object_pairs_hook=unique), sha256(raw).hexdigest()


def _same(first, second):
    # Bool, integer and floating-point counts must not compare interchangeably.
    return json.dumps(first, sort_keys=True, allow_nan=False) == json.dumps(second, sort_keys=True,
                                                                          allow_nan=False)


def _timing(index, stamps):
    limits = index["limits"]
    require(_same(limits, dict(capacity=8, max_enqueue_ns=100_000_000, max_queue_ns=3_000_000_000)),
            "different registered consumer limits")
    depth = index["peak_sampled_depth"]
    require(all(type(limits[k]) is int and limits[k] > 0
                for k in ("capacity", "max_enqueue_ns", "max_queue_ns")) and
            type(depth) is int and 0 < depth <= limits["capacity"], "invalid consumer queue capacity")
    maxima, warnings = {}, {}
    for key, cap in (("enqueue_ns", "max_enqueue_ns"), ("start_to_dequeue_ns", "max_queue_ns")):
        series = index["timing"][key]
        require(list(series) == stamps and all(type(t) is int and t >= 0
                                               for t in series.values()), "consumer latency " + key)
        maxima[cap] = max(series.values())
        warnings[key] = [int(stamp)//TICK for stamp,value in series.items() if value > limits[cap]]
    require(_same(index["timing_warning_versions"], warnings), "inconsistent I/O warning versions")
    return maxima


def audit_consumer(folder, track, ht, seal):
    """Bind a freshly decoded rejection_cdr audit to a separately decoded planner archive.

    The caller checks the registered horizon, controller closure, wire and the
    system-specific journal (Scout joins or TARE triples). No missing frame is
    substituted from the second recording. Receiver arrival order may differ.
    """
    folder = Path(folder)
    n = len(track)
    require(n > 1 and ht["complete"] is True and ht["expected_count"] == n and
            seal.get("complete") is True and isinstance(seal.get("consumer"), dict),
            "incomplete receiver audit or missing consumer seal")
    receiver, receiver_hash = _index(folder, "rejection_cdr")
    planner, planner_hash = _index(folder, "consumer_cdr")
    stamps = [str(v * TICK) for v in range(1, n + 1)]
    receiver_files = {"rejection_cdr.json": receiver_hash,
                      "rejection_cdr.zip": digest(folder / "rejection_cdr.zip")}
    require(receiver_hash == ht["index_sha256"] and
            receiver_files["rejection_cdr.zip"] == ht["archive_sha256"] == receiver["sha256"] and
            all(seal["files"].get(k) == v for k, v in receiver_files.items()),
            "receiver bytes changed since observation audit or seal")
    require(receiver["complete"] is True and receiver["ready"] is True and
            receiver["error"] is None and receiver["errors"] == receiver["loss"] == [] and
            receiver["invalid_packets"] == 0 and receiver["received"] == receiver["written"] and
            set(receiver["frames"]) == set(stamps), "incomplete independent receiver")
    require(planner["schema"] == "planner_join_cdr_v1" and planner["source"] == "planner_raw_join" and
            planner["complete"] is True and planner["error"] is None and
            list(planner["frames"]) == stamps and
            _same(planner["counts"], {k: n for k in TOPICS}) and
            planner["missing_ns"] == {k: [] for k in TOPICS}, "incomplete or unordered consumer")
    for index in (receiver, planner):
        require(index["tick_ns"] == TICK and all(type(index[k]) is int and index[k] == n for k in
                ("expected_count", "count", "continuous_pairs", "total_pairs", "paired_frames")),
                "inconsistent pair counts")
    require(type(planner["accepted_pairs"]) is int and planner["accepted_pairs"] == n,
            "inconsistent accepted pair count")
    maxima = _timing(planner, stamps)

    # Independent archive order is enforced by audit_observations against each
    # index's seq. Only the planner has a dense HT, odom, HT, odom sequence.
    archive = folder / "consumer_cdr.zip"
    with ZipFile(archive) as z:
        members = z.infolist()
        require(len(members) == 2*n, "consumer ZIP member count")
        raw = stored = 0
        for v, stamp in enumerate(stamps):
            pair, other = planner["frames"][stamp], receiver["frames"][stamp]
            require(set(pair) == set(other) == set(TOPICS), "missing pair member at " + stamp)
            for offset, topic in enumerate(TOPICS):
                pos = 2*v + offset
                entry, member = pair[topic], members[pos]
                name = f"{stamp}/{topic.rsplit('/', 1)[1]}.cdr"
                require(member.filename == entry["name"] == name and entry["topic"] == topic and
                        entry["stamp_ns"] == int(stamp) and entry["bytes"] == member.file_size == SIZES[topic]
                        and type(entry["seq"]) is int and entry["seq"] == pos+1 and
                        type(entry["received_ns"]) is int and entry["received_ns"] > 0 and
                        entry["received_ns"] == pair[HT]["received_ns"], "consumer order or group " + name)
                require(all(entry[k] == other[topic][k] for k in
                            ("topic", "stamp_ns", "name", "bytes", "sha256")), "different packet " + name)
                raw += member.file_size
                stored += member.compress_size
    require(raw == planner["raw_bytes"] and stored == planner["stored_payload"],
            "consumer byte totals")
    decoded = audit_observations(folder / "consumer_cdr.json", archive, track, intervals=n-1)
    require(decoded["complete"] is True and planner_hash == decoded["index_sha256"] and
            all(_same(value, ht[k]) for k, value in decoded.items()
                if k not in ("index_sha256", "archive_sha256")), "different decoded observations")
    summary = dict(complete=True, ok=True, count=n, expected_count=n, pairs=n, receiver_compared=True,
                   matched_receiver_packets=2*n, raw_bytes=raw, compressed_bytes=archive.stat().st_size,
                   peak_sampled_depth=planner["peak_sampled_depth"], **maxima,
                   files={"consumer_cdr.zip": decoded["archive_sha256"], "consumer_cdr.json": planner_hash})
    require(_same(summary, seal["consumer"]), "different consumer seal")
    return dict(summary, timing_warning_versions=planner["timing_warning_versions"], decoded_pairs=decoded["paired_count"], receiver_files=receiver_files,
                last_measured_cells=decoded["cell_counts"][-1])
