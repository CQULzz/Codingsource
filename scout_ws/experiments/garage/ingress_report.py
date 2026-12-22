#!/usr/bin/env python3
"""Recheck two closed ingress trials, their baseline comparisons and raw windows."""
import argparse
from collections import Counter
import json
from pathlib import Path

from capture_ingress import verify as verify_window
from check_protocol import digest, require
from compare_ingress_study import compare
from pair_report import summarize
from prepare_ingress import read, verify
from release_ingress import receipt


def arm(folder, d, info):
    closed = receipt(folder, d, info)
    name = closed['run']
    root = folder.parent/name
    old = folder.parent/f'grade10_{d}_probe_01'
    require(closed == read(root/'protocol_check.json'), 'closure record changed')
    comparison = read(folder/(d+'_comparison.json'))['directions'][d]
    # Integer frame keys in the fresh comparison become strings in JSON.
    require(comparison == json.loads(json.dumps(compare(old, root, d), allow_nan=False)), 'comparison changed')
    archived = read(folder/(d+'_cdr.json'))
    require(archived == verify_window(folder/(d+'_capture'), root), 'window changed')
    result = read(root/'result.json')
    direction = read(root/'direction.json')['runs'][0]
    follow = read(root/'ingress.json')
    timing = read(root/'timing.json')
    origin = 0 if d == 'down' else 1
    steps = direction['steps']
    external = [s for s in steps if all(
        part['interpolated_sweep_margin_lower_m'][origin] > 0 for part in s['pieces'])]
    require(len(steps) == result['feedback_intervals'] and result['fixed_prior_cells'] == 17393
            and result['independent_measured_union_matches'] and
            result['frames'] == closed['frames'] == timing['frames'], 'extent mismatch')
    for ledger in (archived['original_sha256'], direction['raw_sha256'], follow['hashes']):
        for f in ('trajectory.jsonl','navigation.jsonl'):
            require(ledger[f] == digest(root/f), 'data changed: '+f)
    require(timing['profile']['terrain_profile'] == 'local_plane' and
            timing['profile']['variance_profile'] == 'cmu' and
            timing['profile']['empty_cell_initialization'] == 'first_valid_batch'
            and timing['profile']['mapper_profile'] == info['mapper_sha256'], 'perception drift')
    if timing['subscriber_timing']['invalid_frames']:
        require(timing['points_to_navigation_status_ms'] is None, 'invalid callback timing')
    rows = [json.loads(line) for line in (root/'trajectory.jsonl').read_bytes().splitlines()]
    counts = Counter('forward' if s['signed_m'] > 0 else 'reverse' if s['signed_m'] < 0 else
                     'pivot' if s['turn_rad'] else 'stop' for s in rows[1:])
    status = [r['result'] for r in
              (json.loads(line) for line in (root/'navigation.jsonl').read_bytes().splitlines())
              if r['topic'] == 'navigation_status']
    first = {k:r['first_difference_v'] for k,r in comparison['stages'].items()}
    names = ('result.json','direction.json','protocol_check.json','context_cdr.json','lane.json',
             'timing.json','ingress.json','sweep.json','beams.json','trajectory.jsonl','navigation.jsonl')
    return dict(run=name, frames=result['frames'], actual_steps=counts, arrived=result['arrived'],
                mission_passed=result['mission_passed'], stop_reason=result['finished'],
                slope=result['slope'], end_map_xyz=result['final_map_xyz'], delta_z_m=result['delta_z_m'],
                path_3d_m=result['distance_3d_m'], first_rejection=result['first_rejection'],
                coverage_direct_m2=result['final_measured_m2'], fixed_prior_cells=result['fixed_prior_cells'],
                whole_prism_first_outside_ns=result['whole_prism_first_outside_ns'],
                sweep_ok=result['sweep_ok'], checked_beams=result['beam_samples_checked'],
                beams_ok=result['beams_ok'], conflict_or_unsupported=result['executed_conflict_or_unsupported_ns'],
                fully_outside_own_start_disk=dict(steps=len(external),
                    measured_sweep=Counter(s['executed_after']['source'] for s in external),
                    authorized_support=Counter(s['plan_before']['source'] for s in external),
                    authorized_gates=Counter(s['gates_before']['source'] for s in external)),
                middle_both_priors_excluded=direction['region_summaries']['middle'],
                paired_frames=comparison['paired_frames'], first_difference_v=first,
                same_inputs_through_v=comparison['identical_sensor_pose_ht_prefix'],
                v145={k:status[144].get(k) for k in ('prefix_source','status','word','planned_end')},
                v169=comparison['focus']['169'], archived_window_samples=archived['samples'],
                motion_from_first_final_plan={k:follow.get(k) for k in (
                    'first_final_route_v','first_final_route_ingress','translations','next_command_nonzero_turns',
                    'opposite_turn_pairs','distinct_xyz','motion_rejections','first_target_skipped',
                    'non_skipped_mismatches')},
                callback_inversions=timing['subscriber_timing']['invalid_frames'],
                cuda_median_ms={k:timing[k]['median'] for k in ('map_ms','ht_ms')},
                file_sha256={f:digest(root/f) for f in names})


def report(folder):
    info = verify(folder, sealed=True)
    release = read(folder/'released.json')
    require(release['GPU_use_released'] and release['lock_available']
            and release['preflight_sha256'] == digest(folder/'preflight.json'), 'invalid release')
    directions = ('down','up')
    trials = [arm(folder, d, info) for d in directions]
    require(release['runs'] == [receipt(folder, d, info) for d in directions], 'unmatched runs')
    pair = read(folder/'ingress_opposed.json')
    observed = summarize(*(folder.parent/t['run'] for t in trials))
    require(pair == json.loads(json.dumps(observed, allow_nan=False)), 'opposed pair changed')
    names = ['preflight.json','released.json','ingress_opposed.json'] + [
        d+suffix for d in directions for suffix in ('_exit.json','_comparison.json','_cdr.json',
                                                    '_capture/records.jsonl','_capture/summary.json','_launch.bash')]
    return dict(changed_runtime_files=info['changed_files'], old_engine=info['old_engine_sha256'],
                new_engine=info['new_engine_sha256'], patch=info['patch_sha256'], trials=trials,
                opposed={k:pair[k] for k in ('both_completed','observed_both','travelled_both',
                                               'common_length_xy_m','gate_minima_summary')},
                file_sha256={f:digest(folder/f) for f in names},
                scope='Two serial runs of one straight grade, each compared with its own original probe. '
                      'An extra read-only observer saved five topics at v167 through v173. '
                      'Old paths have summaries only. First motion after a decision appears one frame later. '
                      'Prior cells do not enter measured coverage. External steps exclude the crossing interval. '
                      'CUDA events do not measure total latency.')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('folder', type=Path)
    print(json.dumps(report(cli.parse_args().folder.resolve()), indent=2, allow_nan=False))
