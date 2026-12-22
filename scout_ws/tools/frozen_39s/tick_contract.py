"""Compare exact 100 ms execution predictions against complete and censored legs.

Reads only local audit and Gazebo traces. No ROS, model, planner, simulator or GPU calls.
"""
import json
import math
from pathlib import Path
import hashlib

HERE=Path(__file__).resolve().parent
TICK=100_000_000
V=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),
   (-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
ALPHA=tuple(math.atan2(y,x) for x,y in V)


def expand(start,word):
    """Input 4 cm lattice address and full path word. No continuous ingress."""
    i,j,h,g=start
    ticks=[]
    for c in word:
        if c in ('F','R'):
            g=1 if c=='F' else -1
            x,y=V[h]
            i,j=i+g*x,j+g*y
            distance=g*.04*math.hypot(x,y)
            while abs(distance)>1.e-5:
                ds=math.copysign(min(.06,abs(distance)),distance)
                ticks.append([ds,0.])
                distance-=ds
        elif c in ('+','-'):
            k=(h+(1 if c=='+' else -1))%16
            yaw=math.remainder(ALPHA[k]-ALPHA[h],math.tau)
            h=k
            while abs(yaw)>=1.e-6:
                da=math.copysign(min(.12,abs(yaw)),yaw)
                ticks.append([0.,da])
                yaw-=da
        else:
            raise ValueError('The frozen 12-leg test corpus contains only F R + -')
    ticks.append([0.,0.])
    return [i,j,h,g],ticks


def read(policy):
    d=HERE.parent/('indoor_explorelongrviz'+policy+'39')
    trace=[json.loads(r) for r in (d/'trajectory.jsonl').read_text().splitlines()]
    raw=(d/'audit.jsonl').read_bytes()
    nav={r['result']['stamp_ns']:r['result'] for r in map(json.loads,raw.splitlines())
         if r['topic']=='navigation_status'}
    plans=[r for r in nav.values() if r['version']==r.get('decision_version') and r.get('exploration_choice')]
    records=[]
    for r in plans:
        assert r['ingress']=='' and r['status']=='verified'
        n=r['decision_id']
        ch=r['exploration_choice']
        end,a=expand(r['grid_root'],r['word'])
        assert end==ch['end']
        tr=[s for s in trace if nav.get(s['source_plan_ns'],{}).get('decision_id')==n]
        assert tr and tr[0]['source_plan_ns']==r['stamp_ns']
        assert all(s['source_plan_ns']==s['nav_ack_ns']==s['stamp_ns']-TICK and
                   s['source_version']==nav[s['nav_ack_ns']]['version'] for s in tr)
        err=max(math.dist(x,[s['signed_m'],s['turn_rad']]) for x,s in zip(a,tr))
        assert err<1.e-6
        done=tr[-1]['state']=='reached'
        if done:
            assert len(a)==len(tr) and tr[-1]['stamp_ns']-r['stamp_ns']==len(a)*TICK
            assert tr[-1]['signed_m']==tr[-1]['turn_rad']==0.
        else:
            assert len(tr)<len(a) and tr[-1]==trace[-1]
        row=dict(version=r['version'],decision_id=n,start=r['grid_root'],end=end,word=r['word'],
                 nominal_ns=ch['ns'],predicted_ticks=len(a),predicted_ns=len(a)*TICK,
                 actual_ticks=len(tr) if done else None,observed_ticks=len(tr),
                 observed_max_action_error=err,settled=done,source_policy=ch['policy'],
                 same_menu=ch['same_menu'])
        if ch.get('continuation')=='verified':
            next_end,b=expand(end,ch['next_word'])
            assert next_end==ch['next_end'] and next_end[:3]==ch['next_goal'][:3]
            assert r['successor']['verified'] and ch['total_ns']==r['successor']['total_ns']
            row.update(next_word=ch['next_word'],next_end=next_end,next_margin=ch['next_margin'],
                       next_ticks_unexecuted=len(b),next_ns_unexecuted=len(b)*TICK,
                       pair_ticks_predicted=len(a)+len(b),pair_ns_predicted=(len(a)+len(b))*TICK,
                       nominal_pair_ns=ch['total_ns'],predicted_union=ch['predicted_union'],
                       next_target=r['successor']['target'])
        records.append(row)
    return dict(audit_sha256=hashlib.sha256(raw).hexdigest(),records=records)


if __name__=='__main__':
    output=dict(tick_ns=TICK,sim_speed_mps=.6,sim_turn_rate_radps=1.2,
                scope='v1 ordered lattice paths with no ingress. Exactly one stopped confirmation tick per leg. Predicted next legs are not executed trajectories.',
                rate=read('rate'),pair=read('pair'))
    all_legs=output['rate']['records']+output['pair']['records']
    full=[row for row in all_legs if row['settled']]
    output.update(complete_legs=len(full),censored_legs=len(all_legs)-len(full),
                  complete_observed_ticks=sum(row['actual_ticks'] for row in full),
                  complete_predicted_ticks=sum(row['predicted_ticks'] for row in full),
                  complete_leg_max_error=max(row['observed_max_action_error'] for row in full))
    assert len(full)==12 and output['complete_observed_ticks']==output['complete_predicted_ticks']
    (HERE/'tick_contract.json').write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')
    print({k:v for k,v in output.items() if k not in ('rate','pair')})
    for k in ('rate','pair'):
        print(k,[(r['version'],r['predicted_ticks'],r['actual_ticks'],r.get('next_ticks_unexecuted')) for r in output[k]['records']])
