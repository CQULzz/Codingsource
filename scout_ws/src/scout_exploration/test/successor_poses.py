"""Read only the original Indoor 390-entity study. No new routing or HT replay."""
from collections import Counter
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path

from receipt_audit import POLICIES, TICK, check, controls, digest

WS = Path(__file__).resolve().parents[3]
ARCHIVE = WS/'evidence/exploration/path_ticks_receipts'
TRIAL = WS/'evidence/sim/path_ticks.AQnGQM55'
PIN = "192a669e8604cba516b9816300de041b60480e2617637d2f53f57bd64950c01c"
FAMILIES = ('approximation','verification')


def receipts(policy, expected):
    raw = (TRIAL/policy/'feedback/trajectory.jsonl').read_bytes()
    check(sha256(raw).hexdigest()==expected, 'different controller archive')
    rows = raw.splitlines()
    check(len(rows)==390, 'wrong entity horizon')
    result = {}
    for v,line in enumerate(rows[1:],1):
        entity = json.loads(line)
        x = entity['source_status']
        check(v==x['version']==entity['source_version'] and
              x['map_ns']==x['stamp_ns']==entity['nav_ack_ns']==v*TICK, 'receipt order')
        if x['decision_version']!=v or x['bootstrap']:
            continue
        c = x['exploration_choice']
        a = c['route_audit']
        check(c['policy']==policy and c['next_goal'] is None and x['ok'] and
              c['index']==a['ordered'][0][0] and x['word']==a['menu']['first'][c['index']][1],
              'unexpected dispatched first leg')
        result[v]=a
    return result


def path(start,word):
    """Use exact directed lattice edges to detect an initial reversal, ignoring pivots."""
    u = start
    edges = []
    for c in word:
        z = controls(u,c)[0]
        if u[:2]!=z[:2]:
            edges.append((tuple(u[:2]),tuple(z[:2])))
        u = z
    end,cmd = controls(start,word)
    check(end==u and cmd[-1]==(0.,0.),'missing arrival')
    return dict(end=end,ticks=len(cmd),translate=sum(d!=0 for d,_ in cmd),
                turn=sum(a!=0 for _,a in cmd),ack=1,
                reverse_ticks=sum(d<0 for d,_ in cmd)),edges


def keys(row):
    return row['first_index'],tuple(row['goal'])


def review(s,arms,geometry):
    v = s['version']
    a,b,c = [d[v] for d in arms]
    m = a['menu']
    check(m==b['menu']==c['menu'] and
          all(r['menu_sha256']==s['menu_sha256']==digest(m) and
              r['evidence_sha256']==s['evidence_sha256'] and r['ordered'][0]==s['best_single']
              for r in (a,b,c)) and m['first']==s['first_menu'] and
          m['proposed']==[[z['first_index'],z['goal']] for z in s['attempted']] and
          len(m['ingress'])==1 and not a['attempted_pairs'], 'not the same state or menu')
    check(geometry['menu']==s['menu_sha256'], 'different geometry menu')
    proposed = {(z['i'],tuple(z['goal'])):z for z in geometry['offered']}
    direct = [r for r in c['failures'] if r['start']==m['root']]
    check(all([r for r in a0['failures'] if r['start']==m['root']]==direct for a0 in (a,b)),
          'different direct failures')
    first = []
    edges = []
    for i,(u,w,_,t,g) in enumerate(m['first']):
        p,e=path(m['root'],w)
        check(p['end']==u and p['ticks']==t and 0<t<=150 and g>0, 'first order mismatch')
        first.append(dict(index=i,**p,gain=g,dispatched=i==s['best_single'][0]))
        edges.append(e)
    trials = []
    for n,z in enumerate(s['attempted']):
        i,g = keys(z)
        start = first[i]['end']
        gt = proposed[(i,g)]
        check(start==z['start']==gt['start'] and gt['bound']==z['lower_ticks'], 'different start or time')
        available = [q['index'] for q in first if q['end'][:2]==list(g[:2])]
        pose = [k for k in available if first[k]['end'][:3]==list(g[:3])]
        reason = [r for r in direct if r['goal']==list(g)]
        check(len(pose)+len(reason)==1, 'missing or duplicate direct result')
        why = [r for r in c['failures'] if r['start']==start and r['goal']==list(g)]
        check(len(why)==int(z['verification']=='hybrid_budget') and
              all(r['status']==z['verification'] and r['causes']==z['causes'] for r in why),
              'unmatched query failure')
        q = dict(id=n,first=i,start=start,goal=list(g),direct_xy=available,direct_pose=pose,
                 direct_failure=reason or None,lower_ticks=z['lower_ticks'],
                 geometry_ticks=gt['nominal_choice_ticks'],verified_status=z['verification'],
                 geometric_status=z['approximation'],verification_failure=why or None)
        for family,arm in zip(FAMILIES,(b,c)):
            hit=[r for r in arm['ordered'] if r[:2]==[i,list(g)]]
            check(len(hit)==int(z[family]=='ranked'), 'unexpected ranked pair')
            if not hit:
                q[family]=None
                continue
            _,_,ticks,count,w=hit[0]
            p,e=path(start,w)
            row=next(r for r in s['ranked'][family] if r['first']==i and r['goal']==list(g))
            check(p['end']==row['end'] and w==row['word'] and
                  first[i]['ticks']+p['ticks']==ticks==row['ticks'] and
                  count==row['union_count'] and ticks<=150 and
                  (family!='approximation' or w==gt['nominal_word']), 'unmatched continuation')
            prefix=0
            for (u,v0),(v1,u1) in zip(reversed(edges[i]),e):
                if (u,v0)!=(u1,v1): break
                prefix+=1
            q[family]=dict(leg=p,total=ticks,count=count,extra=count-first[i]['gain'],
                    direct_pose_gear=[k for k in pose if first[k]['end']==p['end']],
                    reverse_prefix_edges=prefix,translation_edges=len(e),
                    minimum_extra_count_to_win=row['min_extra_count_to_beat_best_rate'])
        trials.append(q)
    def heading_pairs(mode):
        out=[]
        for x,y in combinations(trials,2):
            left,right = (('first','goal') if mode=='goal' else ('goal','start'))
            if x[left]==y[left] and x[right][:2]==y[right][:2] and x[right][2]!=y[right][2]:
                out.append([x['id'],y['id']])
        return out
    # A novel endpoint may be reached through another already offered pose.
    # This records a shared verified prefix only, not a proposed replacement.
    prefixes=[]
    for x,y in combinations(s['ranked']['verification'],2):
        if x['first']!=y['first']: continue
        short,long=sorted((x,y),key=lambda r:len(r['word']))
        if not long['word'].startswith(short['word']): continue
        suffix=long['word'][len(short['word']):]
        follow,_=path(short['end'],suffix)
        check(follow['end']==long['end'] and short['ticks']+follow['ticks']-1==long['ticks'],
              'bad common suffix accounting')
        prefixes.append(dict(first=x['first'],via=short['end'],to=long['end'],tail=suffix,
            direct_anchor=[p['index'] for p in first if p['end']==short['end']],
            additional_ticks=follow['ticks']-1,additional_count=long['union_count']-short['union_count']))
    return dict(version=v,menu=s['menu_sha256'],first=first,trials=trials,
                same_first_goal_heading=heading_pairs('goal'),
                same_goal_first_heading=heading_pairs('start'),matched_prefixes=prefixes)


def compute():
    raw=(ARCHIVE/'successor_dominance.json').read_bytes()
    check(sha256(raw).hexdigest()==PIN,'different source audit')
    prior=json.loads(raw)
    geo=json.loads((ARCHIVE/'geometry.json').read_bytes())
    check(prior['trial']==TRIAL.name and geo['trajectory_sha256']==prior['trajectory_sha256'][POLICIES[1]],
          'different study')
    data=[receipts(k,prior['trajectory_sha256'][k]) for k in POLICIES]
    snapshots={r['version']:r for r in geo['snapshots']}
    check(all(set(r)==set(snapshots)=={s['version'] for s in prior['branches']} for r in data),
          'choice versions differ')
    runs=[review(s,data,snapshots[s['version']]) for s in prior['branches']]
    summary={}
    for label,available in (('direct_xy',True),('no_direct_xy',False)):
        pool=[(s['version'],q) for s in runs for q in s['trials'] if bool(q['direct_xy'])==available]
        ok=[(v,q) for v,q in pool if q['verification']]
        summary[label]=dict(attempts=len(pool),bounds_over=sum(z['lower_ticks']>150 for _,z in pool),
            unique_xy=len({(v,*q['goal'][:2]) for v,q in pool}),
            bound_survivors=dict(Counter(z['verified_status'] for _,z in pool if z['lower_ticks']<=150)),
            direct_failed_before_verification=dict(Counter(z['direct_failure'][0]['status'] for _,z in pool
                                                          if z['direct_failure'])),
            outcomes=dict(Counter(z['verified_status'] for _,z in pool)),
            approximate_ranked=sum(bool(z['approximation']) for _,z in pool),
            verified_unique_xy=len({(v,*q['goal'][:2]) for v,q in ok}),
            verified_with_pose=sum(bool(z['direct_pose']) for _,z in ok),
            verified_with_pose_gear=sum(bool(z['verification']['direct_pose_gear']) for _,z in ok),
            verified_starting_with_reverse_edge=sum(z['verification']['reverse_prefix_edges']>0 for _,z in ok))
    check(sum(z['attempts'] for z in summary.values())==len([1 for r in prior['branches'] for _ in r['attempted']])
          and sum(z['outcomes'].get('ranked',0) for z in summary.values())==prior['summary']['verification']['ranked'],
          'budget and ranking partition mismatch')
    return dict(source=PIN,geometry_sha256=sha256((ARCHIVE/'geometry.json').read_bytes()).hexdigest(),study=prior['study_sha256'],trajectory=prior['trajectory_sha256'],summary=summary,
        definitions='All costs include one ACK per station. Null continuation means no archived ranked word. '
          'A direct candidate is an eligible single on this same menu. Distinct positions are versioned. '
          'Geometry does not grant motion. No direction is classified as forced retreat.',branches=runs)


if __name__=='__main__':
    print(json.dumps(compute(),indent=2,allow_nan=False))
