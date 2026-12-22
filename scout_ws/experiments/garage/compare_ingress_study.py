#!/usr/bin/env python3
"""Read-only comparison of closed probe and ingress Garage runs.

Run with --direction down or up for a single pair, or omit it for both.
--self-check reads only the original probe runs, twice. No ROS or GPU imports.
"""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

from audit_navigation import require
from check_protocol import EVIDENCE, mismatch
from compare_prefix import action, records
from lane import RECORD
from prepare_ingress import OLD, NEW


ENGINE = 'scout_navigation/engine.py'
WINDOW = range(167, 174)
INPUTS = ('cloud', 'odometry', 'entity', 'ht_cdr')
ROUTE = ('status', 'ok', 'revalidated', 'intermediate', 'prefix_source', 'planned_end',
         'path_poses', 'ingress', 'word', 'terminal_word', 'why', 'at_final_goal')
EXCLUDED = ('received_ns', 'wall_ns', 'map_ms', 'planner_ms')


def pick(row, fields):
    return {key: row[key] for key in fields}


def normalized(source):
    # The two sealed Python overlays have different directory names.
    result = {k.split('/pinned/')[-1]: v for k, v in source.items()}
    require(len(result) == len(source) == 47 and ENGINE in result, 'incomplete or aliased code ledger')
    return result


def read_run(root, direction, expected):
    require((root/'result.json').is_file() and (root/'finish.log').is_file(),
            f'{root.name} has no closed result')
    data = records(root)  # Includes cross-topic, geometry, command and final-ack checks.
    meta = data['meta']
    code = normalized(meta['code_sha256'])
    sign = 1 if direction == 'down' else -1
    require(code[ENGINE] == expected and data['profile'] == 'probe' and
            meta['arguments']['max_frames'] == '320' and
            math.dist(data['result']['target'], [0., sign*10., sign*math.pi/2]) < 1.e-7 and
            math.dist(data['poses'][0, :2], [40., 39. if sign > 0 else 49.]) < 1.e-7,
            'unexpected revision, profile or direction')
    raw = (root/'navigation.jsonl').read_bytes()
    require(sha256(raw).hexdigest() == data['hashes']['navigation.jsonl'], 'changed navigation file')
    by_stamp = {}
    for line in raw.splitlines():
        event = json.loads(line)
        if event['topic'] == 'global_path':
            stamp = event['stamp_ns']
            require(stamp not in by_stamp, 'duplicate global path')
            by_stamp[stamp] = event
    require(sorted(by_stamp) == data['stamps'], 'missing or extra global path')
    frames = []
    for v, (t, r, s, ht, packet) in enumerate(zip(data['stamps'], data['rows'], data['status'],
                                                  data['ht'], data['packets'], strict=True), 1):
        require(t == v*100_000_000 == r['stamp_ns'] == s['stamp_ns'] == ht['stamp_ns'],
                'inconsistent simulation clock')
        path = data['paths'][t]
        if path['poses'] >= 2:
            require(len(path['next_xy']) == 2 and math.isfinite(path['next_yaw']),
                    'missing path successor')
        # Exclude the embedded full-grid digest from the lane comparison.
        # A change elsewhere in the map does not imply that this strip changed.
        lane = packet.tobytes()[RECORD.fields['centre_ij'][1]:]
        def clean(item):
            return {k: value for k, value in item.items() if k not in EXCLUDED}
        frames.append(dict(
            cloud=pick(r, ('points', 'cloud_sha256')),
            beam_samples=pick(r, ('beams',)),
            odometry=pick(r, ('odom_xyz', 'odom_xyzw', 'odom_xyyaw')),
            entity=pick(r, ('x', 'y', 'z', 'roll', 'pitch', 'yaw', 'entity_xyzw', 'map_x', 'map_y')),
            command=pick(r, ('signed_m', 'turn_rad')),
            authorization=pick(r, ('source_version', 'source_plan_ns', 'nav_ack_ns')),
            controller=pick(r, ('state', 'reason')),
            ht_cdr=pick(ht, ('ht_sha256',)),
            lane_payload=dict(sha256=sha256(lane).hexdigest()),
            grid_root=pick(s, ('grid_root',)), route=pick(s, ROUTE),
            path_summary=clean(path), global_path_summary=clean(by_stamp[t]),
            navigation_status=clean(s)))
    data.update(frames=frames, code=code)
    return data


def ranges(versions):
    """Inclusive runs of frame numbers, lossless even when outputs rejoin."""
    out = []
    for v in versions:
        if not out or out[-1][1]+1 != v:
            out.append([v, v])
        else:
            out[-1][1] = v
    return out


def compare_stage(a, b, key):
    count = min(len(a), len(b))
    different = [i+1 for i in range(count) if a[i][key] != b[i][key]]
    first = different[0] if different else None
    detail = None
    if first:
        left, right = a[first-1][key], b[first-1][key]
        fields = mismatch(left, right)
        detail = dict(fields=fields, probe={k: left[k] for k in fields if k in left},
                      candidate={k: right[k] for k in fields if k in right})
    return dict(identical_initial_frames=first-1 if first else count, first_difference_v=first,
                different_frames=len(different), equal_frames=count-len(different),
                different_v_ranges=ranges(different), first_difference=detail)


def snapshot(data, v):
    if not 1 <= v <= len(data['frames']):
        return None
    f = data['frames'][v-1]
    row = data['rows'][v-1]
    step = None
    if v < len(data['frames']):
        after = data['rows'][v]
        step = dict(observed_v=v+1, action=action(after), source_version=after['source_version'],
                    signed_m=after['signed_m'], turn_rad=after['turn_rad'],
                    measured_delta_xyz=[b-a for a, b in zip(row['odom_xyz'], after['odom_xyz'], strict=True)],
                    measured_delta_yaw=math.remainder(after['yaw']-row['yaw'], math.tau))
    path = f['path_summary']
    return dict(stamp_ns=row['stamp_ns'], measured_xyyaw=row['odom_xyyaw'], grid_root=f['grid_root']['grid_root'],
                command_into_frame=f['command'], cloud_sha256=row['cloud_sha256'],
                ht_sha256=f['ht_cdr']['ht_sha256'], status=f['route']['status'],
                prefix_source=f['route']['prefix_source'], ingress=f['route']['ingress'],
                word=f['route']['word'], poses=path['poses'], next_xy=path.get('next_xy'),
                next_yaw=path.get('next_yaw'), authorized_step=step)


def summary(data, n):
    outcome = data['result']
    return dict(run=data['name'], frames=len(data['frames']), engine_sha256=data['code'][ENGINE],
                unpaired_v_range=[n+1, len(data['frames'])] if len(data['frames']) > n else None,
                outcome=pick(outcome, ('mission_passed', 'arrived', 'remaining_m', 'final_map_xyz',
                                       'first_rejection', 'finished')), file_sha256=data['hashes'])


def compare(reference, candidate, direction, self_check=False):
    require((reference.resolve() == candidate.resolve()) == self_check, 'wrong self-check mode')
    left = read_run(reference, direction, OLD)
    right = read_run(candidate, direction, OLD if self_check else NEW)
    for key in ('arguments', 'assets_sha256', 'python'):
        require(left['meta'][key] == right['meta'][key], f'{key} differ')
    changed = mismatch(left['code'], right['code'])
    require(changed == ([] if self_check else [ENGINE]), 'unplanned source differences')
    a, b = left['frames'], right['frames']
    n = min(len(a), len(b))
    stages = {k: compare_stage(a, b, k) for k in a[0]}
    same = [k for k, s in stages.items() if not s['different_frames']]
    different = [k for k in stages if k not in same]
    if self_check:
        require(not different and len(a) == len(b) and left['hashes'] == right['hashes'],
                'self-check did not reproduce identical closed records')
    first = min((stages[k]['first_difference_v'] for k in different), default=None)
    focus = {}
    for v in WINDOW:
        equal = [k for k in stages if a[v-1][k] == b[v-1][k]] if v <= n else []
        focus[v] = dict(paired=v <= n, same=equal,
                        different=[k for k in stages if k not in equal] if v <= n else [],
                        probe=snapshot(left, v), candidate=snapshot(right, v))
    return dict(direction=direction, self_check=self_check, changed_runtime_files=changed,
                probe=summary(left, n), candidate=summary(right, n), paired_frames=n,
                same_through_paired_extent=same, different_in_paired_extent=different,
                first_difference_v=first,
                first_differing_stages=[k for k in different if stages[k]['first_difference_v'] == first],
                identical_sensor_pose_ht_prefix=min(stages[k]['identical_initial_frames'] for k in INPUTS),
                stages=stages, focus=focus)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--evidence', type=Path, default=EVIDENCE)
    cli.add_argument('--direction', choices=('down', 'up', 'both'), default='both')
    cli.add_argument('--self-check', action='store_true')
    args = cli.parse_args()
    directions = ('down', 'up') if args.direction == 'both' else (args.direction,)
    result = {}
    for d in directions:
        probe = args.evidence/f'grade10_{d}_probe_01'
        trial = probe if args.self_check else args.evidence/f'grade10_{d}_ingress_01'
        result[d] = compare(probe, trial, d, args.self_check)
    output = dict(mode='probe_self_check' if args.self_check else 'closed_pair_comparison',
                  excluded_fields=EXCLUDED, directions=result, comparator_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
                  scope='Exact recorded values and hashes at equal simulation stamps. A command observed at v '
                        'comes from v-1, except for the initial stationary frame. Missing tails are unpaired. '
                        'Cloud hashes cover PointCloud2.data. HT hashes cover subscriber-serialized GridMaps. '
                        'Path summaries and planner words do not establish equality of every waypoint. '
                        'Changing a route does not establish a change in movement or its cause. '
                        'A self-check is not evidence of a second trial.')
    print(json.dumps(output, allow_nan=False, separators=(',', ':')))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        sys.exit(f'comparison unavailable: {exc}')
