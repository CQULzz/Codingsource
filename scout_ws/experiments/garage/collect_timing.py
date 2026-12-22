#!/usr/bin/env python3
"""Extract per-frame GPU and subscriber timing without retaining large logs."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics

import numpy as np


def timing(folder, log):
    profile = None
    metrics = {}
    log_raw = log.read_bytes()
    for line in log_raw.decode().splitlines():
        if '[scout_perception]: {' not in line:
            continue
        packet = json.loads(line.split('[scout_perception]: ', 1)[1])
        if 'device' in packet:
            if profile is not None:
                raise ValueError('multiple GPU sessions in one log')
            profile = packet
        elif 'ns' in packet:
            if packet['ns'] in metrics:
                raise ValueError('duplicate GPU result')
            metrics[packet['ns']] = packet
    if (not profile or profile['terrain_profile'] != 'local_plane' or profile['variance_profile'] != 'cmu'
            or profile['weight_sha256'] != '0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4'):
        raise ValueError('expected CMU, local_plane and original model parameters')
    observations = {}
    nav_raw = (folder/'navigation.jsonl').read_bytes()
    for line in nav_raw.splitlines():
        event = json.loads(line)
        if event['topic'] not in ('points', 'ht', 'navigation_status'):
            continue
        content = event.get('result', event)
        pair = observations.setdefault(content['stamp_ns'], {})
        if event['topic'] in pair:
            raise ValueError(f"duplicate {event['topic']} at {content['stamp_ns']}")
        pair[event['topic']] = event['received_ns']
        if event['topic'] == 'points':
            pair['width'] = event['points']
    if not metrics or sorted(observations) != sorted(metrics):
        raise ValueError('missing GPU or wire metrics')
    stamps = sorted(metrics)
    data, inversions = [], []
    for index, stamp in enumerate(stamps, 1):
        row = metrics[stamp]
        times = observations[stamp]
        if (row['source'] != 'sim' or row['frame'] != index or stamp != index*100_000_000
                or set(times) != {'points', 'ht', 'navigation_status', 'width'}
                or times['width'] != row['points']):
            raise ValueError(f'inconsistent frame, source, topics or point count at {stamp}')
        if not all(math.isfinite(row[k]) and row[k] >= 0 for k in
                   ('map_ms', 'ht_ms', 'pipeline_ms', 'process_publish_ms')):
            raise ValueError(f'bad perception time at {stamp}')
        delta = times['navigation_status'] - times['points']
        if not times['points'] < times['ht'] < times['navigation_status']:
            inversions.append(dict(frame=index, stamp_ns=stamp,
                                   received_ns={k: times[k] for k in ('points', 'ht', 'navigation_status')},
                                   ht_minus_points_ns=times['ht']-times['points'],
                                   status_minus_ht_ns=times['navigation_status']-times['ht'],
                                   status_minus_points_ns=delta))
        data.append([stamp, row['points'], row['map_ms'], row['ht_ms'], row['pipeline_ms'],
                     row['process_publish_ms'], round(delta*1.e-6, 4)])
    # Independent subscriber callbacks may be reordered across topics. Keep
    # the raw timestamps of each anomaly, never impute latency or publish
    # a summary selected on the observed sign of the interval.
    if inversions:
        for event in data:
            # Keep CUDA-event timings only. Process wall times are still
            # available verbatim in the input log for separate diagnostics.
            event[4:] = [None, None, None]
    def summary(column):
        values = [v[column] for v in data]
        return dict(first=values[0], median=round(statistics.median(values),4),
                    p95=round(float(np.percentile(values, 95)),4), max=max(values))
    return dict(profile=profile, frames=len(data),
                peak_bytes={k:max(v[k] for v in metrics.values()) for k in
                            ('torch_peak_bytes','torch_reserved_bytes','cupy_pool_bytes')},
                map_ms=summary(2), ht_ms=summary(3), pipeline_ms=None if inversions else summary(4),
                points_to_navigation_status_ms=None if inversions else summary(6),
                subscriber_timing=dict(valid=not inversions, invalid_frames=len(inversions),
                    reason='cross_topic_callback_order' if inversions else None, anomalies=inversions),
                input_sha256=dict(perception_log=hashlib.sha256(log_raw).hexdigest(),
                                  navigation_jsonl=hashlib.sha256(nav_raw).hexdigest()),
                fields=['stamp_ns', 'points', 'map_ms', 'ht_ms', 'pipeline_ms',
                        'process_publish_ms', 'points_to_navigation_status_ms'],
                events=data,
                scope='map_ms and ht_ms are CUDA-event times. pipeline_ms and process_publish_ms '
                      'are local process wall times. Allocator counters are separate and not device-wide usage. '
                      'Subscriber intervals are callback gaps, not pipeline latency. Any non-monotone '
                      'points, HT, status order suppresses all wall-time results for the run. Signed '
                      'timestamp differences are diagnostics only. No missing intervals are imputed.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('log', type=Path)
    args = parser.parse_args()
    report = timing(args.directory, args.log)
    (args.directory / 'timing.json').write_text(json.dumps(report, separators=(',', ':'), allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('fields','events')}, indent=2))
