"""Independent viewpoint and evidence multiplicity for the saved 64-frame real prefix."""
from argparse import ArgumentParser
from collections import Counter,defaultdict
from hashlib import sha256
from itertools import combinations
from math import dist
from pathlib import Path
import json
import numpy as np


def check(ok,why):
    if not ok:
        raise ValueError(why)


def span(records):
    return max((dist(a['origin'],b['origin']) for a,b in combinations(records,2)),default=0.)


def report(records):
    out=dict(cells_with_any=sum(bool(r) for r in records),joint_pairs=sum(map(len,records)),
        cells_with_two=sum(len(r)>=2 for r in records),
        cells_one_width=sum(span(r)>=.11653 for r in records),
        cells_one_diameter=sum(span(r)>=.32918 for r in records),
        distinct_stamps=len({z['frame'] for r in records for z in r}))
    spans=[span(r) for r in records]
    out['separation_m_p0_25_50_75_100']=np.percentile(spans,[0,25,50,75,100]).tolist()
    return out


def evaluate(folder):
    pre=json.loads((folder/'preflight.json').read_text())
    baseline=next(x for x in pre['candidates'] if x['folder']==pre['selected'])
    ext=np.asarray(baseline['first_base_from_lidar'])
    old=json.loads((folder/'hard_history.json').read_text())
    checks={}
    observations={}
    head,*entries=map(json.loads,(folder/'capture.jsonl').read_text().splitlines())
    for r in entries:
        n=r['frame']
        path=folder/'registered'/f'frame_{n:04}.npz'
        checks[n]=sha256(path.read_bytes()).hexdigest()
        check(checks[n]==r['npz_sha256'],'prefix map changed')
        with np.load(path,allow_pickle=False) as p:
            check(int(p['ns'])==r['ns']==old['frames'][n-1]['ns'],'timestamp')
            origin=(p['base']@ext)[:2,3]
            a=120+np.rint(p['xy'][:2]/.04).astype(int)
            observations[n]=(origin.tolist(),a,p['me'],p['fresh'],p['hard'],p['ob'])
    check(len(observations)==head['frames']==64,'missing prefix')
    rows=[]
    groups=defaultdict(list)
    for record in old['records']:
        q=np.asarray(record['cell'])
        low=np.asarray(record['first_hard_details']['neighbour_cell'])
        stops=record['first_overlap']
        last=record['last_hard']
        paired=[]
        for state in record['states']:
            n=state['frame']
            if n<=last or n>stops or not state['high'] or not state['low']:
                continue
            origin,a,m,f,h,o=observations[n]
            ii,jj=a-q
            low_ix=tuple(a-low)
            twin=bool(m[ii,jj] and m[low_ix] and f[ii,jj] and f[low_ix])
            area=np.s_[ii-2:ii+3,jj-2:jj+3]
            bound=max(map(abs,state['range_m']))
            row=dict(frame=n,ns=state['ns'],origin=origin,both_fresh=twin,
                 window_fresh=int(f[area].sum()),window_measured=int(m[area].sum()),
                 window_obstacles=int(o[area].sum()),window_hard=int(h[area].sum()),
                 largest_abs_dz=bound,mean_dz=state['high']['mean']-state['low']['mean'])
            paired.append(row)
            if twin:
                groups[n].append(row['mean_dz'])
        both=[z for z in paired if z['both_fresh']]
        strict=[z for z in both if z['window_fresh']==25]
        rows.append(dict(cell=q.tolist(),low=low.tolist(),last_hard=last,first_overlap=stops,
                  jointly_observed=paired,paired_baseline=span(paired),fresh_baseline=span(both),
                  all_25_baseline=span(strict)))
    check(len(rows)==old['cells'] and sum(len(r['jointly_observed']) for r in rows)==334,'old interval mismatch')
    pairs=[r['jointly_observed'] for r in rows]
    both=[[z for z in a if z['both_fresh']] for a in pairs]
    complete=[[z for z in a if z['window_fresh']==25] for a in both]
    clean=[[z for z in a if z['window_measured']==25] for a in both]
    means={k:float(np.mean(v)) for k,v in groups.items()}
    drops=[float(np.mean([x for k,x in means.items() if k!=n])) for n in means]
    return dict(source=folder.name,history_sha256=sha256((folder/'hard_history.json').read_bytes()).hexdigest(),
        cells=len(rows),raw_joint=report(pairs),fresh_joint=report(both),measured_window=report(clean),
        fresh_window=report(complete),max_abs_endpoint_difference=max(r['largest_abs_dz'] for a in pairs for r in a),
        independent_stamp_diagnostics=dict(distinct_sensor_stamps=len(means),
          multiplicity=dict(Counter(len(v) for v in groups.values())),mean_of_scan_means_m=float(np.mean(list(means.values()))),
          leave_one_scan_out_min_max_m=[min(drops),max(drops)],mean_per_scan_m=means),
        scope='One fixed trajectory, prefix only. Optical XY separation measures viewpoint diversity, not independence. '
        'Joint raw tests use unfiltered published reference cells and non-body rays, not the private native valid flag. '
        'No changed supports, decisions, estimated safety, scene-level confidence or reconstructed maps.',rows=rows)


if __name__=='__main__':
    a=ArgumentParser(description=__doc__)
    a.add_argument('prefix',type=Path)
    print(json.dumps(evaluate(a.parse_args().prefix),indent=2,allow_nan=False))
