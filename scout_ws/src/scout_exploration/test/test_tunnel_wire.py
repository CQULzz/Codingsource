"""Old CDR packets exercise the inspectable subset. Never construct a terminal status."""
from contextlib import closing
from hashlib import sha256
from importlib.util import module_from_spec, spec_from_file_location
from io import BytesIO
import json
from pathlib import Path
import sqlite3
from struct import unpack_from
from tempfile import TemporaryDirectory

import pytest

from tunnel_observations import audit_observations
from tunnel_wire import (EXEC, NAV, PATH, TOPICS, archived, check_published, inspect_messages,
                         read_path, text_message)

SIM = Path(__file__).resolve().parents[3]/"evidence/sim"
TUNNEL = "tunnel_explorewirecmu01"
RUNS = {TUNNEL:(61,126), "indoor_explorewire01":(79,162), "indoor_farwirecmu01":(82,167),
        "indoor_farwire01":(64,132), "indoor_raw01":(32,67)}


def packet_source(run):
    folder = SIM/run
    path = folder/"observations/observations_0.db3"
    if not path.exists():
        pytest.skip("requires historical archive "+run)
    with (folder/"trajectory.jsonl").open() as f:
        trace = list(map(json.loads,f))
    with (folder/"audit.jsonl").open() as f:
        nav = [q["result"] for q in map(json.loads,f) if q["topic"] == "navigation_status"]
    rows = []
    with closing(sqlite3.connect(path.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)) as db:
        for topic,raw in db.execute("""SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                WHERE t.name IN (?,?,?,?) ORDER BY m.id""", TOPICS):
            if topic == PATH:
                sec, nano = unpack_from("<iI", raw, 4)
                t = sec*10**9+nano
            else:
                t = text_message(raw)[0]["stamp_ns"]
            rows.append((topic,t,raw))
    return rows, trace, nav


def check(run):
    rows, track, nav = packet_source(run)
    report, bodies = inspect_messages(rows, track, nav, strict=False)
    assert (report["checked_steps"],len(bodies)) == RUNS[run]
    assert report["execution_count"] == len(bodies) and report["commands"] == len(track)-1
    assert report["missing_action_versions"] == list(range(1,len(track)))
    assert not any(row.get("source_status") for row in track)
    if run == TUNNEL:
        assert report["first_motion_counts"] == dict(forward=35,reverse=11,arrival=3,pivot=12)
        assert report["arrivals"] == [22,42,62] and report["execution_states"]["reached"] == 6
    if run == "indoor_farwire01":
        assert report["first_motion_counts"]["refusal"] == 3
    return dict(run=run, complete=False, **report, source_wire_subset_sha256=sha256(
                b"".join(sha256(b).digest() for _,_,b in rows)).hexdigest())


def integration():
    """Repack untouched historical samples to check the new index and the real odom-only tail."""
    original, track, nav = packet_source(TUNNEL)
    script = SIM/"tunnel_120_capture/packet_store.py"
    if not script.exists():
        pytest.skip("requires Tunnel packet store")
    spec = spec_from_file_location("observation_fixture", script)
    store = module_from_spec(spec)
    spec.loader.exec_module(store)
    db_path = SIM/TUNNEL/"observations/observations_0.db3"
    output = SIM.parent/"exploration/tunnel120"
    with TemporaryDirectory(dir=output,prefix="observation_checks_") as scratch:
        folder = Path(scratch)
        writer = store.PacketStore(folder,len(track))
        with closing(sqlite3.connect(db_path.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)) as db:
            for topic,raw in db.execute("""SELECT t.name,m.data FROM messages m JOIN topics t ON t.id=m.topic_id
                    ORDER BY m.id"""):
                if topic in store.TOPICS:
                    assert writer.push(topic,raw,offline=True)
        metadata = writer.close()
        assert not metadata["complete"] and not metadata["errors"] and not metadata["loss"]
        info = json.loads((folder/"wire.json").read_bytes())
        assert list(archived(folder,info)) == original
        report = audit_observations(folder/"rejection_cdr.json", folder/"rejection_cdr.zip",
                                    track, intervals=len(track)-1)
        assert report["paired_count"] == 61 and not report["complete"] and report["first_missing_version"] == 62
        assert report["partial_topics"] == {"62":["/scout/odom"]}
        assert report["cell_counts"] == [row["measured_cells"] for row in nav]
        # ZIP timestamps and receive wall times vary. Report only source-derived quantities.
        cells = report["cell_counts"]
        return dict(run=TUNNEL, controller_authenticated=False, complete=False, true_cdr_pairs=len(cells),
                    prefix_intervals=len(cells)-1, member_for_member_wire_matches=len(original),
                    partial_topics=report["partial_topics"], cell_counts=cells,
                    prefix_integral_m2_s=sum(a+b for a,b in zip(cells,cells[1:]))/12500)


def test_new_packet_store_with_unmodified_old_tunnel_cdr():
    assert integration()["prefix_integral_m2_s"] == 227.81088


@pytest.mark.parametrize("name", RUNS)
def test_old_paths_and_real_step(name):
    check(name)


def test_no_controller_authentication_from_passive_log():
    rows, track, nav = packet_source(TUNNEL)
    with pytest.raises((KeyError, ValueError)):
        inspect_messages(rows, track, nav, strict=True)


def test_no_duplicate_command_or_omitted_feedback():
    rows, track, nav = packet_source(TUNNEL)
    command = next(r for r in rows if r[0] == NAV)
    with pytest.raises(ValueError, match="duplicate command"):
        inspect_messages(rows+[command], track, nav, strict=False)
    assert rows[-1][0] == EXEC
    with pytest.raises(ValueError, match="missing execution feedback"):
        inspect_messages(rows[:-1], track, nav, strict=False)


def test_wrong_first_motion():
    rows, track, nav = packet_source(TUNNEL)
    track[1]["signed_m"] *= -1
    with pytest.raises(ValueError, match="first motion differs"):
        inspect_messages(rows, track, nav, strict=False)


def test_wrong_accepted_nav_type_or_time():
    rows, track, nav = packet_source(TUNNEL)
    nav[0]["version"] = True
    with pytest.raises(ValueError, match="NAV differs"):
        inspect_messages(rows, track, nav, strict=False)
    _, ns, raw = next(r for r in rows if r[0] == PATH)
    with pytest.raises(ValueError, match="stamp/frame"):
        read_path(raw, ns+1)
    with pytest.raises(ValueError, match="short CDR"):
        read_path(raw[:-4], ns)


def test_compare_feedback_sequence_bytes_only():
    # Codec test using the actual historical bytes. No publisher-side log exists for this run.
    rows, _, _ = packet_source(TUNNEL)
    bodies = [text_message(b)[1] for topic,_,b in rows if topic == EXEC]
    source = b"".join(b+b"\n" for b in bodies)
    check_published(BytesIO(source), bodies)
    with pytest.raises(ValueError, match="mismatch"):
        check_published(BytesIO(source[:-1]), bodies)
    with pytest.raises(ValueError, match="tail missing"):
        check_published(BytesIO(source), bodies[:-1])
    with pytest.raises(ValueError, match="mismatch"):
        check_published(BytesIO(source), [bodies[1],bodies[0],*bodies[2:]])


if __name__ == "__main__":
    print(json.dumps(dict(scope="Historical Path, NAV, physical first motion and execution CDR only. "
                          "No actions topic, embedded source status, terminal receipt or outgoing feedback log. "
                          "Publisher-byte comparison is tested separately as a codec only.",
                          runs=[check(run) for run in RUNS], new_archive_on_old_data=integration()),
                     allow_nan=False, separators=(",",":")))
