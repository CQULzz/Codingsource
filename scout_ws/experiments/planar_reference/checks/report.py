"""Produce a flat, complete table from the two closed runs and the independent audit."""
import csv
import hashlib
import json
import math
from pathlib import Path
import argparse
import re
ROOT = Path(__file__).resolve().parents[3]/'evidence/garage/planar_reference_01'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_data(folder):
    manifest = json.loads((folder/'complete.json').read_text())
    assert all(digest(folder/name) == value for name, value in manifest['hashes'].items())
    return {r['tag']:r for r in map(json.loads, (folder/'timings.jsonl').read_bytes().splitlines()) if 'tag' in r}


def all_rows(audit):
    primary, repeat = [ROOT/audit[k] for k in ['first','repeat']]
    first, second = read_data(primary), read_data(repeat)
    assert audit['results_sha256'] == digest(primary/'results.jsonl') == digest(repeat/'results.jsonl')
    assert len(first) == len(second) == len(audit['checked']) == 18
    for row, test in zip(map(json.loads, (primary/'results.jsonl').read_bytes().splitlines()),
                         audit['checked'], strict=True):
        tag = row['tag']
        assert test['tag'] == tag
        time, alt = first[tag], second[tag]
        route, sweep, preview = [row.get(k,{}) for k in ('route','sweep','preview')]
        failure = test['fixed_dp']['final_denials']
        why = sorted(set((r['issue'], tuple(r['key']), r['hard']) for r in failure))
        certificate = row['search']
        assert row['executed'] is False
        data = dict(tag=tag, status=row['status'], ns=row['state']['ns'], prefix_sha256=row['state']['prefix_sha256'],
                    xy_sha256=row['xy_sha256'], xy_nodes=certificate['nodes'], xy_length_m=certificate['length_m'],
                    xy_cost=certificate['cost'], dijkstra_gap=test['xy']['astar_gap'], expanded=certificate['expanded'],
                    heap_pops=certificate['pops'], stale=certificate['stale'], clearance_m=row['min_clearance_m'],
                    missing_path_samples=row['sources'].get('missing_off_prior',0),
                    prior_support_path_samples=row['sources'].get('prior_support',0),
                    prior_missing_score_path_samples=row['sources'].get('prior_missing_score',0),
                    requests=row['work']['requests'], cache_misses_and_replay=row['work']['fresh'],
                    action_candidates=row['dp']['candidates'], denied_choices=len(row['dp']['denials']),
                    exhausted_step=row['dp'].get('exhausted'), last_denials_reason_key_hard=json.dumps(why),
                    nominal_m_equivalent=route.get('nominal_with_connectors'), route_m=route.get('metres'),
                    abs_yaw_deg=math.degrees(route['abs_yaw_rad']) if row['ok'] else None,
                    drive_forward=route.get('forward'), drive_reverse=route.get('reverse'), spins=route.get('pivots'),
                    terminal_gear=route.get('gear'), checked_terminal_gears=json.dumps(test['fixed_dp']['terminal_gears']),
                    swept_measured=sweep.get('swept_measured_cells'), swept_prior=sweep.get('swept_prior_cells'),
                    swept_expired_prior=sweep.get('swept_expired_prior_cells'), scored_gates=sweep.get('scored_gates'),
                    prior_gates=sweep.get('prior_gates'), gate_margin=sweep.get('verdict',[None]*3)[2],
                    first_ds_m=preview.get('ds'), first_yaw_rad=preview.get('yaw'), dispatched=False,
                    query_cpu_ms=time['total']['cpu_ns']/1.e6, query_wall_ms=time['total']['wall_ns']/1.e6,
                    repeat_cpu_ms=alt['total']['cpu_ns']/1.e6, repeat_wall_ms=alt['total']['wall_ns']/1.e6)
        for phase in ('layer_ingress','scalar_map','astar','freeze_xy','endpoints','fixed_dp','atomic_replay',
                      'egress','continuous_audit','first_control_preview'):
            data[phase+'_cpu_ms'] = time['phases'][phase]['cpu_ns']/1.e6 if phase in time['phases'] else None
        yield data


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--audit', default='independent')
    ap.add_argument('--out', required=True)
    args = ap.parse_args()
    assert all(re.fullmatch('[A-Za-z0-9_-]+', v) for v in vars(args).values())
    rows = list(all_rows(json.loads((ROOT/(args.audit+'.json')).read_bytes())))
    assert len(rows) == 18
    with (ROOT/(args.out+'.csv')).open('x', newline='') as f:
        out = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator='\n')
        out.writeheader()
        out.writerows(rows)
