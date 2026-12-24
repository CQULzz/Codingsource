"""Replay a frozen Indoor/Tunnel return capture without launching ROS or a vehicle.

The first execution_status for each scan describes the previous dispatch.
Later updates carrying that same scan's new plan are not feedback for its input.
All inputs and compared outputs must be hash-bound by the capture manifest.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from time import perf_counter

from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String

from scout_navigation.engine import Engine
from scout_navigation.handoff import Handoff, deadline_ns
from scout_navigation.messages import (RoadmapBuffer, RouteBuffer, TrajectoryBuffer,
                                       decode_grid, stamp_ns, xytheta)
from scout_navigation.node import Planner


def normalized(row):
    if isinstance(row, dict):
        return {k: normalized(v) for k, v in row.items() if k not in ('map_ms', 'planner_ms', 'scoring_ms')}
    if isinstance(row, list):
        return [normalized(v) for v in row]
    return row


class Sink:
    def publish(self, message):
        self.message = message


def index_manifest(path):
    records = {}
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            row = json.loads(line)
            if row['file'] in records:
                raise ValueError('repeated filename in capture manifest')
            records[row['file']] = row
    return records


def read_sample(directory, manifest, number, topic, stamp_ns_expected):
    name = f'{number:04d}_{topic}.cdr'
    row = manifest[name]
    blob = (directory / name).read_bytes()
    if (type(row['version']) is not int or row['version'] != number or row['topic'] != topic
            or type(row['stamp_ns']) is not int or row['stamp_ns'] != stamp_ns_expected or
            sha256(blob).hexdigest() != row['sha256']):
        raise ValueError(f'frame {number} invalid manifest entry for {topic}')
    return blob


def matches_cdr(blob, message):
    # CycloneDDS pads received samples to a four-byte boundary. Compare
    # every serialized byte, allowing only that exact trailing zero padding.
    payload = serialize_message(message)
    return blob == payload or blob == payload + bytes(-len(payload) % 4)


def apply_feedback(engine, event, number):
    if event.get('sync_nav') is not True:
        raise ValueError(f'frame {number} asynchronous execution feedback')
    if any(type(event.get(k)) is not int for k in ('path_stamp_ns', 'nav_ack_ns')):
        raise ValueError(f'frame {number} invalid feedback timestamps')
    if number == 1:
        if (event['state'] != 'idle' or event['path_stamp_ns'] != -1 or event['nav_ack_ns'] != -1
                or event.get('source_version') is not None):
            raise ValueError('unexpected initial execution state')
        return
    if (event['path_stamp_ns'] != engine.issued_ns or event['nav_ack_ns'] != engine.issued_ns
            or type(event['source_version']) is not int or event['source_version'] != engine.issued_version):
        raise ValueError(f'frame {number} feedback does not match the previous dispatch')
    if not engine.feedback(event['state'], event['path_stamp_ns'], event['source_version']):
        raise ValueError(f'frame {number} rejected feedback')


def replay(directory, count, delay, profile, policy):
    manifest = index_manifest(directory.parent / 'arrival.jsonl')
    topics = ('observed', 'untraversed', 'trajectory', 'roadmap', 'exploration_targets',
              'goal', 'global_path', 'actions', 'path', 'navigation_status')
    engine = Engine('', sim_prior=True, mode='exploration', policy=policy)
    state = SimpleNamespace(e=engine, sim=True, handoff=Handoff(deadline_ns(delay), profile),
                            _trajectory_buffer=TrajectoryBuffer(), _roadmap_buffer=RoadmapBuffer(),
                            _route_buffer=RouteBuffer(),
                            issue_header=lambda: state.header, get_logger=lambda: logger)
    logger = SimpleNamespace(info=lambda unused: None)
    counters, statuses = Counter(), Counter()
    timings = []
    for number in range(1, count+1):
        expected_ns = manifest[f'{number:04d}_ht.cdr']['stamp_ns']

        def raw(topic):
            return read_sample(directory, manifest, number, topic, expected_ns)

        odom = deserialize_message(raw('odom'), Odometry)
        grid = deserialize_message(raw('ht'), GridMap)
        event = json.loads(deserialize_message(raw('execution_status'), String).data)
        state.header, state.last = grid.header, stamp_ns(grid.header)
        if (expected_ns != state.last or stamp_ns(odom.header) != state.last or
                type(event['stamp_ns']) is not int or event['stamp_ns'] != state.last or
                odom.header.frame_id != 'map' or grid.header.frame_id != 'map' or
                odom.child_frame_id != 'base_footprint'):
            raise ValueError(f'frame {number} input stamp or coordinate frame')
        apply_feedback(engine, event, number)
        v = odom.twist.twist.linear.x
        gear = (1 if v > 0 else -1) if abs(v) > .025 else None
        state.z = odom.pose.pose.position.z
        state.out = {topic: Sink() for topic in topics}
        start = perf_counter()
        engine.ingest(decode_grid(grid), xytheta(odom.pose.pose), gear=gear)
        state.handoff.on_map(engine, height=state.z)
        Planner.publish(state)
        total = (perf_counter()-start)*1000
        for topic, sink in state.out.items():
            if topic == 'goal' and engine.target is None:
                if hasattr(sink, 'message') or (directory / f'{number:04d}_goal.cdr').exists():
                    raise ValueError(f'frame {number} unexpected goal')
                continue
            blob = raw(topic)
            if topic == 'navigation_status':
                row = json.loads(sink.message.data)
                actual = normalized(row)
                expected = normalized(json.loads(deserialize_message(blob, String).data))
                if actual != expected:
                    fields = sorted(k for k in actual.keys() | expected.keys() if actual.get(k) != expected.get(k))
                    raise ValueError(f'frame {number} status mismatch {fields}')
                statuses[row['status']] += 1
                timings.append([row['map_ms'], row['planner_ms'], total])
            elif not matches_cdr(blob, sink.message):
                raise ValueError(f'frame {number} differs in {topic} CDR')
            counters[topic] += 1
        if number % 50 == 0:
            print(number, dict(statuses), np.median(timings[-50:], axis=0), flush=True)
    print(json.dumps(dict(frames=count, checked=counters, status=statuses,
                          manifest_samples=3*count+sum(counters.values()),
                          timing=['map', 'plan', 'offline_decode_to_sink'], warmup=3,
                          median_ms=np.median(timings[3:], axis=0).round(3).tolist())))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('wire', type=Path, help="wire directory beside the archived arrival.jsonl")
    parser.add_argument('--frames', type=int, required=True)
    parser.add_argument('--return-after-s', default='30')
    parser.add_argument('--return-profile', default='detour')
    parser.add_argument('--policy', default='pair_path_ticks')
    args = parser.parse_args()
    if args.frames < 4:
        parser.error('need at least four frames')
    replay(args.wire, args.frames, args.return_after_s, args.return_profile, args.policy)
