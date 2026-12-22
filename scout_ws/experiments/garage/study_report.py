#!/usr/bin/env python3
"""Summarize *closed* frozen Garage arms, preserving inconclusive and failed results."""
import argparse
from collections import Counter
import json
from pathlib import Path

from check_protocol import check_run, digest, require
from study_release import closed, prepare


def read(path):
    return json.loads(path.read_bytes())


def receipt(folder, arm):
    root = folder.parent/arm['run']
    check = read(root/'protocol_check.json')
    expected = check_run(folder,root,folder/'pinned')
    require(check['profile_check']==expected and check['returncode']==0 and
            all(check[k]==v for k,v in closed(folder,arm).items()), 'closed run changed')
    outcome = read(root/'result.json')
    h = read(root/'context_cdr.json')
    frames = {f['version']:f for f in h['frames']}
    require(set(frames)=={144,145,146} and h['run']==root.name, 'missing full GridMaps')
    for v,entry in frames.items():
        require(digest(root/f'ht_{v*100000000}.cdr.gz')==entry['archive_sha256'], 'changed archived grid')
    timing = read(root/'timing.json')
    require(timing['input_sha256']==dict(perception_log=check['process_log_sha256'],
            navigation_jsonl=expected['navigation_sha256']), 'unmatched timing')
    require(timing['profile']['terrain_profile']=='local_plane' and
            timing['profile']['empty_cell_initialization']=='first_valid_batch' and
            timing['profile']['variance_profile']=='cmu','perception settings changed')
    require(outcome['frames']==expected['frames'] and outcome['navigation_sha256']==expected['navigation_sha256']
            and outcome['trajectory_sha256']==digest(root/'trajectory.jsonl') and
            outcome['fixed_prior_cells']==17393 and outcome['independent_measured_union_matches'],
            'run and verification differ')
    steps = [json.loads(s) for s in (root/'trajectory.jsonl').read_bytes().splitlines()]
    actions = Counter('forward' if x['signed_m']>0 else 'reverse' if x['signed_m']<0 else
                      'pivot' if x['turn_rad'] else 'hold' for x in steps[1:])
    files = ['result.json','context_cdr.json','lane.json','direction.json','protocol_check.json',
             'refusal.json','timing.json','beams.json','sweep.json']
    ingress = None
    if (root/'ingress.json').is_file():
        files.append('ingress.json')
        data=read(root/'ingress.json')
        require(data['hashes']['trajectory.jsonl']==outcome['trajectory_sha256'] and
                data['hashes']['navigation.jsonl']==outcome['navigation_sha256'],'unbound ingress')
        ingress={k:v for k,v in data.items() if k not in ('trace','hashes')}
    return dict(run=root.name,started_utc=check['started_utc'],finished_utc=check['finished_utc'],
                frames=outcome['frames'],action_counts=actions,arrived=outcome['arrived'],
                mission_passed=outcome['mission_passed'],finished=outcome['finished'],
                path_m=outcome['distance_3d_m'],map_xyz=outcome['final_map_xyz'],delta_z=outcome['delta_z_m'],
                remaining_m=outcome['remaining_m'],first_rejection=outcome['first_rejection'],
                observed_union_m2=outcome['final_measured_m2'],fixed_prior_cells=outcome['fixed_prior_cells'],
                full_vehicle_outside_ns=outcome['whole_prism_first_outside_ns'],
                flags=outcome['executed_conflict_or_unsupported_ns'],sweep_ok=outcome['sweep_ok'],
                beam_count=outcome['beam_samples_checked'],beams_ok=outcome['beams_ok'],
                cuda_event_median_ms=dict(map=timing['map_ms']['median'],ht=timing['ht_ms']['median']),
                callback_inversions=timing['subscriber_timing']['invalid_frames'],
                decision_cdr={v:f['grid_cdr_sha256'] for v,f in frames.items()},
                ingress=ingress,file_sha256={k:digest(root/k) for k in files})


def contrast(folder,direction):
    data = read(folder/(direction+'_same_version.json'))
    previous = read(folder/(direction+'_historical_to_progress.json'))
    require(data['same_recorded_code'] and not data['same_recording'] and
            previous['candidate']['run']==data['reference']['run'], 'unpaired trials')
    a,b = data['reference'],data['candidate']
    for run in (a,b):
        root = folder.parent/run['run']
        for file,h in run['hashes'].items():
            require(digest(root/file)==h, 'input has changed: '+file)
    review = {}
    for run in (a,b):
        first = run['reference_window']['145']
        review[run['profile']] = dict(run=run['run'],decision={k:first[k] for k in (
            'status','ok','stats','planned_end','word','prefix_source','probe_proof','detour_proof',
            'terminal_reason','next_step','ht_sha256','cloud_sha256')},
            new_prefix_choices=run['new_prefix_choices'],revalidations=run['revalidations'],
            observed_motion_sources=run['motions_by_authorizing_source'],
            observed_probe_activations=run['proof_backed_probe_choices_with_immediate_movement'],
            first_valid_readers=run['first_valid_score'],matched_reader_uses=run['first_matched_forward_use'],
            missing_or_low_on_matched_use=run['unavailable_matched_uses'],
            first_beyond_old_stop=run['first_position_beyond_old_stop_v'],
            all_seven_valid=run['all_tracked_measured_and_scored_at_or_after_reference_v'],
            final_route=run['first_final_route_at_or_after_reference_v'],
            first_motion_on_final_route=run['first_feedback_on_final_route_after_reference_v'])
    return dict(previous_revision_contrast=previous['comparison'],
                same_version_identical_inputs_through_v145=data['identical_inputs_through_reference'],
                first_differences=data['comparison'],arms=review)


def summarize(folder):
    lock = read(folder/'released.json')
    plan = read(folder/'four_arm_plan.json')
    require(prepare(folder)==plan and lock['GPU_use_released'] and
            lock['plan_sha256']==digest(folder/'four_arm_plan.json') and
            lock['runs']==[closed(folder,arm) for arm in plan['arms']], 'missing closure evidence')
    table = [receipt(folder,arm) for arm in plan['arms']]
    require(all(a['finished_utc']<b['started_utc'] for a,b in zip(table,table[1:])),
            'overlapping trials')
    opposed = {}
    for policy in ('progress','probe'):
        pair = read(folder/(policy+'_opposed.json'))
        expect = [r['run'] for r in table if '_'+policy+'_' in r['run']]
        require([x['name'] for x in pair['runs']]==expect and pair['same_recorded_code_and_assets'],
                'opposed runs mislabeled')
        for run in pair['runs']:
            root=folder.parent/run['name']
            require(all(digest(root/k)==h for k,h in run['hashes'].items()),'changed paired input')
        opposed[policy] = {k:pair[k] for k in ('both_completed','observed_both','travelled_both',
            'common_verified_edges','common_length_xy_m','gate_minima_summary')}
    names = ['four_arm_plan.json','released.json','manifest.json','pinned/identity.json']
    names += [p+'_opposed.json' for p in ('progress','probe')]
    names += [d+'_'+s+'.json' for d in ('down','up') for s in ('same_version','historical_to_progress')]
    return dict(frozen_revision=read(folder/'pinned/identity.json')['revision'],arms=table,
                comparisons={d:contrast(folder,d) for d in ('down','up')},opposed=opposed,
                files_sha256={k:digest(folder/k) for k in names},
                scope='Separate, serial runs of one grade. Coverage counts measured cells only. '
                      'Motions are classified by the authorizing state, not inferred from a planned word. '
                      'No private search outcome, unavailable score or independent repetition is inferred. '
                      'Timings use CUDA events only. Arrival and vehicle clearance are separate criteria.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('protocol',type=Path)
    print(json.dumps(summarize(parser.parse_args().protocol.resolve()),indent=2,allow_nan=False))
