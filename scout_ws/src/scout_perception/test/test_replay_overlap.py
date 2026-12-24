"""Exercise the actual one-frame replay scheduler without a GPU or a DDS participant."""
import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest
from std_msgs.msg import Header, String

from scout_perception import node


def replay(monkeypatch, *, frames=4, limit=0, fail=None):
    main = threading.get_ident()
    workers = set()
    events = []
    second_ready = threading.Event()
    logs = []
    alive = True

    def worker():
        assert threading.get_ident() != main
        workers.add(threading.get_ident())

    def reader():
        worker()
        try:
            for index in range(1, frames+1):
                worker()
                events.append(('read', index))
                header = Header()
                header.stamp.sec = index
                yield SimpleNamespace(header=header), None, None, np.zeros(3), (0, 1)
        finally:
            worker()
            events.append(('close', None))

    class Replay(node.Perception):
        def __init__(self):
            self.overlap_replay = self.sync_nav = True
            self.count = 0
            self.limit = limit
            self.hold = False
            self.rate = 1e9
            self.awaiting_ns = self.ack = None
            self.bag_path = 'test-input'
            self.engine = SimpleNamespace(bind_replay_worker=worker)
            self.odom = self.ht = SimpleNamespace(get_subscription_count=lambda: 1)
            self.input_frames = reader

        def count_publishers(self, topic):
            return 1

        def get_logger(self):
            return SimpleNamespace(info=logs.append)

        def _prepare(self, scan, base, lidar):
            worker()
            index = scan.header.stamp.sec
            events.append(('prepare', index))
            if index == 2:
                second_ready.set()
                if fail == 'inference':
                    raise ValueError('failed prediction')
            return node.time.monotonic(), index

        def _publish(self, start, index):
            assert threading.get_ident() == main
            assert self.awaiting_ns == index*10**9
            assert index == self.count+1
            if index > 1:
                assert ('ack', index-1) in events
            events.append(('publish', index))
            self.count += 1

    def spin(instance, timeout_sec):
        nonlocal alive
        assert threading.get_ident() == main
        index = instance.count
        assert index and instance.ack is None
        if index == 1 and frames >= 2 and limit != 1:
            assert second_ready.wait(timeout=5)
            # Inference can finish, but its result is still private.
            assert ('publish', 2) not in events and ('read', 3) not in events
        if fail == 'shutdown':
            alive = False
            return
        def reply(offset, status):
            instance.on_status(String(data=json.dumps(dict(
                stamp_ns=index*10**9+offset, status=status))))
        reply(1, 'verified')
        reply(-1, 'input_rejected')
        assert instance.ack is None
        reply(0, 'input_rejected' if fail == 'rejected' else 'unsafe_ingress')
        events.append(('ack', index))

    monkeypatch.setattr(node.rclpy, 'ok', lambda: alive)
    monkeypatch.setattr(node.rclpy, 'spin_once', spin)
    instance = Replay()
    if fail == 'rejected':
        with pytest.raises(RuntimeError, match='rejected map'):
            instance.replay()
    elif fail == 'inference':
        with pytest.raises(ValueError, match='failed prediction'):
            instance.replay()
    elif frames == 0:
        with pytest.raises(RuntimeError, match='No frames'):
            instance.replay()
    else:
        instance.replay()
    # A failed worker may close its cursor before the previous ACK arrives.
    assert len(workers) == 1 and events.count(('close', None)) == 1
    assert [e for e in events if e[0] in ('read', 'prepare', 'close')][-1] == ('close', None)
    assert instance.awaiting_ns is None
    ack = [json.loads(line) for line in logs if 'process_to_ack_ms' in line]
    assert [row['ack_ns'] for row in ack] == [i*10**9 for kind, i in events if kind == 'ack']
    assert all(row['process_to_ack_ms'] >= 0 for row in ack)
    return events


@pytest.mark.parametrize('frames,limit', [(4, 0), (4, 1), (4, 3), (4, 9), (1, 0), (0, 0)])
def test_order_eof_and_exact_limit(monkeypatch, frames, limit):
    events = replay(monkeypatch, frames=frames, limit=limit)
    expected = list(range(1, min(frames, limit or frames)+1))
    for kind in ('read', 'prepare', 'publish', 'ack'):
        assert [i for action, i in events if action == kind] == expected


@pytest.mark.parametrize('fail', ['shutdown', 'rejected', 'inference'])
def test_failure_never_publishes_pending_scan(monkeypatch, fail):
    events = replay(monkeypatch, fail=fail)
    assert [i for kind, i in events if kind == 'read'] == [1, 2]
    assert [i for kind, i in events if kind == 'publish'] == [1]
    assert [i for kind, i in events if kind == 'ack'] == ([1] if fail == 'inference' else [])


def test_publication_rate_cap(monkeypatch):
    now = [1.]
    monkeypatch.setattr(node.rclpy, 'ok', lambda: True)
    def spin(instance, timeout_sec):
        assert 0 < timeout_sec <= .05
        now[0] += timeout_sec
    monkeypatch.setattr(node.rclpy, 'spin_once', spin)
    monkeypatch.setattr(node, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    node.Perception._pace(SimpleNamespace(rate=2.), 1_400_000_000, 1_000_000_000, 1.)
    assert now[0] == pytest.approx(1.2)


@pytest.mark.parametrize("overlap,sync,depth", [(True, True, 8), (False, True, 1), (False, False, 1)])
def test_replay_output_history(monkeypatch, overlap, sync, depth):
    """A planner ACK does not acknowledge a separate recorder's point cloud."""
    import sys
    captured = {}
    config = {"source": "bag", "sync_nav": sync, "overlap_replay": overlap}
    monkeypatch.setattr(node.Node, '__init__', lambda *a: None)
    monkeypatch.setattr(node.recording, "validate", lambda *a: "recording")
    monkeypatch.setattr(node, "TransformBroadcaster", lambda *a: None)
    pipeline = lambda *a, **kw: SimpleNamespace(info={})
    monkeypatch.setitem(sys.modules, 'scout_perception.gpu', SimpleNamespace(Pipeline=pipeline))

    class Probe(node.Perception):
        def declare_parameter(self, name, default):
            return SimpleNamespace(value=config.get(name, default))

        def create_publisher(self, msg_type, name, qos):
            captured[name] = qos

        def create_subscription(self, *args):
            pass

        def get_logger(self):
            return SimpleNamespace(info=lambda msg: None)

    Probe()
    for name in ("points", "odom", "elevation", "ht"):
        qos = captured["/scout/" + name]
        assert qos.depth == (8 if name == "ht" and sync else depth)
        assert qos.durability == node.DurabilityPolicy.TRANSIENT_LOCAL
        assert qos.reliability == node.ReliabilityPolicy.RELIABLE
    assert captured["/clock"].depth == 1
    assert captured["/clock"].reliability == node.ReliabilityPolicy.BEST_EFFORT
