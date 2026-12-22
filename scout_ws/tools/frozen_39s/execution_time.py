"""Compare nominal first-leg time to measured simulated elapsed time, without replanning."""
import json
from pathlib import Path
import statistics

HERE = Path(__file__).resolve().parent


def analyze(arm):
    folder = HERE.parent / ('indoor_explorelongrviz'+arm+'39')
    data = [json.loads(row) for row in (folder/'audit.jsonl').read_text().splitlines()]
    nav = [packet['result'] for packet in data if packet['topic']=='navigation_status']
    trace = [json.loads(row) for row in (folder/'trajectory.jsonl').read_text().splitlines()]
    by_ns = {row['stamp_ns']:row for row in nav}
    selected = [row for row in nav if row.get('decision_version')==row['version']
                and row.get('decision_id') and row.get('exploration_choice') and row['ok']]
    records = []
    for first in selected:
        i = first['decision_id']
        steps = [row for row in trace if by_ns.get(row['source_plan_ns'],{}).get('decision_id') == i]
        assert all(row['nav_ack_ns']==row['stamp_ns']-10**8==row['source_plan_ns'] for row in steps)
        assert all(by_ns[row['source_plan_ns']]['version']==row['source_version'] for row in steps)
        done = next((row for row in steps if row['state']=='reached'),None)
        choice = first['exploration_choice']
        s = first['stamp_ns']
        t = done['stamp_ns'] if done else None
        elapsed = (t-s)/1e9 if t is not None else None
        planned = choice['ns']/1e9
        cutoff = t if t is not None else steps[-1]['stamp_ns']
        rows = [row for row in steps if row['stamp_ns']<=cutoff]
        record = dict(id=i,selection_version=first['version'],target=first['target'],nominal_s=planned,
                      actual_s=elapsed,actual_over_nominal=elapsed/planned if elapsed is not None else None,
                      reached_ns=t,measured_m2_at_selection=first['measured_m2'],
                      reached_delta_m2=(round(by_ns[t]['measured_m2']-first['measured_m2'],8) if t in by_ns else None),
                      first_leg_gain_count=choice['gain'],predicted_union_count=choice['predicted_union'],
                      observed_interval_s=(cutoff-s)/1e9,
                      forward_ticks=sum(row['signed_m']>0 for row in rows),
                      reverse_ticks=sum(row['signed_m']<0 for row in rows),
                      pivot_ticks=sum(row['turn_rad']!=0 for row in rows),
                      stopped_ticks=sum(row['turn_rad']==row['signed_m']==0 for row in rows))
        records.append(record)
    complete=[r for r in records if r['actual_s'] is not None]
    return dict(finished=len(complete),terminal_reached_sim_s=complete[-1]['reached_ns']/1e9 if complete else None,
                summed_nominal_s=sum(r['nominal_s'] for r in complete),
                summed_actual_s=sum(r['actual_s'] for r in complete),
                median_elapsed_to_nominal=statistics.median(r['actual_over_nominal'] for r in complete) if complete else None,
                records=records)


if __name__ == '__main__':
    out = dict(scope='The frozen policy uses a nominal lattice cost plus a 100 ms scan. The controller limits translation to 0.6 m/s and yaw to 1.2 rad/s, with one primitive or partial primitive per 100 ms scan. Actual time is simulated time from choice to first confirmed reached entity. An unfinished leg is censored. Coverage here includes all actual scans along a leg. Predicted frontier counts and measured area have different definitions.',
               rate=analyze('rate'),pair=analyze('pair'))
    (HERE/'execution_time.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    for k in ('rate','pair'):
        print(k,{a:b for a,b in out[k].items() if a!='records'})
        print(out[k]['records'][3])
