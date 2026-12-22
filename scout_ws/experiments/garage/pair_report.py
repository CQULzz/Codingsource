#!/usr/bin/env python3
"""Summarize two closed opposed runs, with hashes and limits on interpretation."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import statistics

from audit_direction import report
from audit_lane import compare
from audit_navigation import require
from lane import RECORD, decode


def read(path):
    return json.loads(path.read_bytes())


def distribution(values):
    return dict(n=len(values), minimum=min(values), median=statistics.median(values),
                maximum=max(values)) if values else None


def refusal_persistence(directory):
    """Track the first missing gate set without migrating or inventing a gate."""
    first = read(directory/'refusal.json')
    if 'stamp_ns' not in first:
        return None
    strip = first['straight_centreline']
    if not strip['available']:
        return dict(available=False)
    indices = [v['local_j'] for v in strip['missing']]
    history = []
    raw = (directory/'lane.bin').read_bytes()
    rows = [json.loads(s) for s in (directory/'navigation.jsonl').read_bytes().splitlines()]
    for i, event in enumerate(r for r in rows if r['topic']=='ht'):
        if event['stamp_ns'] < first['stamp_ns']:
            continue
        packet = decode(raw[i*RECORD.itemsize:(i+1)*RECORD.itemsize],event)
        j0 = int(packet['centre_ij'][1])-120
        if not packet['in_view'] or any(not 0<=j-j0<=240 for j in indices):
            history.append('not_recorded')
            continue
        scores = packet[strip['travel_channel']]
        available = sum(float(scores[j-j0])>=0. for j in indices)
        history.append('all_available' if available == len(indices) else
                       'partial' if available else 'all_unavailable')
    return dict(first_frame=first['frame'], reason=first['original_verdict'], stats=first['stats'],
                remaining_m=first['remaining_m'], post_rejection_stops=first['subsequent_stopped'],
                post_rejection_commands=first['subsequent_commands'], body_cells=strip['required_body_cells'],
                direct=strip['direct'], veto=strip['veto'], hard=strip['hard'],
                front_channel=strip['travel_channel'], required_fronts=strip['required_gates'],
                scored=strip['scored'], minimum_valid=strip['min_current_valid_score'],
                first_missing_local_indices=indices, later_observations_including_first=dict(Counter(history)),
                historical_low=strip['first_below_050_by_local_j'], full_ht_saved=first['retained_complete_ht'])


def summarize(down, up):
    roots = [down,up]
    info = [read(p/'run.json') for p in roots]
    require(info[0]['assets_sha256'] == info[1]['assets_sha256'] and
            info[0]['code_sha256'] == info[1]['code_sha256'], 'different assets or implementation')
    args = [entry['arguments'] for entry in info]
    require(args[0].keys() == args[1].keys() and
            {k for k in args[0] if args[0][k] != args[1][k]} == {'spawn_xyz','spawn_yaw','goal'},
            'asymmetric settings')
    audit = report(roots)
    lane = compare(roots)
    runs = []
    for root, a, b in zip(roots,audit['runs'],lane['runs'],strict=True):
        outcome=read(root/'result.json')
        time=read(root/'timing.json')
        ticks = [json.loads(s) for s in (root/'trajectory.jsonl').read_bytes().splitlines()]
        require(time['input_sha256']['perception_log']==sha256((root/'process.log').read_bytes()).hexdigest()
                and time['input_sha256']['navigation_jsonl']==outcome['navigation_sha256'],
                'timing records do not match run')
        require(a['candidate_direction']==b['direction']+'hill', 'direction disagreement')
        region = a['region_summaries']['middle']
        runs.append(dict(name=root.name, direction=b['direction'], frames=outcome['frames'],
                         complete=outcome['mission_passed'], angular_steps=sum(t['turn_rad']!=0 for t in ticks),
                         reverse_steps=sum(t['signed_m']<0 for t in ticks),
                         actions=outcome['actions'], feedback_intervals=outcome['feedback_intervals'],
                         xyz=outcome['final_map_xyz'], distance_3d_m=outcome['distance_3d_m'],
                         delta_z_m=outcome['delta_z_m'], measured_m2=outcome['final_measured_m2'],
                         whole_prism_first_outside_ns=outcome['whole_prism_first_outside_ns'],
                         sweep_ok=outcome['sweep_ok'], sample_beams_ok=outcome['beams_ok'],
                         middle=region, strict_traversal_criteria=a['criteria'],
                         observations=b['observed_counts'], actual_edges=b['distinct_forward_segments'],
                         scored_and_direct_actual_edges=b['verified_actual_segments'],
                         stage_medians_ms={'map':time['map_ms']['median'],'ht':time['ht_ms']['median']},
                         subscriber_inversions=time['subscriber_timing']['invalid_frames'],
                         first_rejection=refusal_persistence(root), hashes=b['hashes']))
    pair=lane['pair']
    minima=pair['gate_minima']
    for item in minima:
        item['world_y_m'] = [round(39.+.04*(item['j']+offset),2) for offset in (0,1)]
    values = {k:distribution([p[k] for p in minima])
              for k in ('down_map_s2','down_map_s6','up_map_s2','up_map_s6')}
    return dict(same_recorded_code_and_assets=True, common_arguments={k:v for k,v in args[0].items()
                    if k not in ('spawn_xyz','spawn_yaw','goal')}, both_completed=audit['ok'],
                runs=runs, shared_middle_candidate_edges=64, observed_both=pair['observed_counts'],
                travelled_both=pair['counts'], common_verified_edges=pair['verified_actual'],
                common_length_xy_m=.04*len(pair['verified_actual']), gate_minima_summary=values,
                gate_minima=minima, scope=lane['scope']+' Separate runs have different sensor histories. '
                    'Each listed edge is one spatial sample, not an independent trial. A search limit '
                    'does not identify a unique failure cause or the missing full map.')


if __name__ == '__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('down',type=Path)
    cli.add_argument('up',type=Path)
    args=cli.parse_args()
    print(json.dumps(summarize(args.down,args.up), indent=2, allow_nan=False))
