"""Offline return capture checks do not require a simulator or vehicle."""
from hashlib import sha256
import json

import pytest
from rclpy.serialization import serialize_message
from std_msgs.msg import String

from compare_return import apply_feedback, index_manifest, matches_cdr, normalized, read_sample


def test_cdr_alignment_only_allows_zero_tail():
    for n in range(4):
        msg = String(data='a'*n)
        encoded = serialize_message(msg)
        padded = encoded + bytes(-len(encoded) % 4)
        assert matches_cdr(encoded, msg) and matches_cdr(padded, msg)
        assert not matches_cdr(encoded[:-1], msg)
        assert not matches_cdr(padded+b'\0', msg)
        assert not matches_cdr(padded[:-1]+b'\1', msg)
        assert not matches_cdr(b'\1'+padded[1:], msg)


def test_manifest_is_bound_to_bytes_version_and_topic(tmp_path):
    data = b'a sample'
    path = tmp_path / '0001_ht.cdr'
    path.write_bytes(data)
    entry = dict(file=path.name, version=1, stamp_ns=100, topic='ht', sha256=sha256(data).hexdigest())
    line = json.dumps(entry)+'\n'
    manifest = tmp_path / 'arrival.jsonl'
    manifest.write_text(line)
    records = index_manifest(manifest)
    assert read_sample(tmp_path, records, 1, 'ht', 100) == data
    for changed in ({'version': 2}, {'version': True}, {'topic': 'odom'}, {'sha256': '0'*64},
                    {'stamp_ns': 101}, {'stamp_ns': 100.0}):
        with pytest.raises(ValueError):
            read_sample(tmp_path, {path.name: dict(entry, **changed)}, 1, 'ht', 100)
    manifest.write_text(line+line)
    with pytest.raises(ValueError, match='repeated'):
        index_manifest(manifest)


def test_comparison_keeps_non_timing_decisions():
    a = {'planner_ms': 1., 'points': [{'scoring_ms': 2., 'yaw': .7}], 'stamp_ns': 1}
    assert normalized(a) == {'points': [{'yaw': .7}], 'stamp_ns': 1}
    assert normalized(a) != normalized(dict(a, stamp_ns=2))
    assert normalized(a) != normalized(dict(a, timeout_ms=100))


def test_feedback_requires_previous_path_version_and_ack():
    from types import SimpleNamespace

    calls = []
    engine = SimpleNamespace(issued_ns=100, issued_version=1,
                             feedback=lambda *args: not calls.append(args))
    idle = dict(sync_nav=True, state='idle', path_stamp_ns=-1, nav_ack_ns=-1)
    apply_feedback(engine, idle, 1)
    event = dict(sync_nav=True, state='tracking', path_stamp_ns=100, nav_ack_ns=100, source_version=1)
    for invalid in (dict(sync_nav=False), dict(source_version=2), dict(source_version=True),
                    dict(nav_ack_ns=90), dict(path_stamp_ns=90), dict(nav_ack_ns=100.0),
                    dict(path_stamp_ns=100.0)):
        with pytest.raises(ValueError):
            apply_feedback(engine, dict(event, **invalid), 2)
    with pytest.raises(ValueError):
        apply_feedback(engine, event, 1)
    assert not calls
    apply_feedback(engine, event, 2)
    assert calls == [('tracking', 100, 1)]
