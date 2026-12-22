"""Summarize the complete fixed trajectory from the two read-only replay listeners."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from math import dist
import numpy as np


def require(test,why):
    if not test:
        raise ValueError(why)


def intervals(sequence):
    runs=[]
    for n in sequence:
        if not runs or runs[-1][1]!=n-1:
            runs.append([n,n])
        else:
            runs[-1][1]=n
    return runs


def timeline(folder):
    raw=folder/'capture.jsonl'
    head,*rows=map(json.loads,raw.read_text().splitlines())
    main=[json.loads(r) for r in (folder/'replay.jsonl').read_text().splitlines()]
    states=[r['result'] for r in main if r['topic']=='navigation_status']
    require(len(states)==len(rows)==head['count'],'incomplete stream')
    poses=[]
    reasons=Counter()
    all_counts=Counter()
    body=[]
    for i,(r,s) in enumerate(zip(rows,states,strict=True),1):
        require(r['ns']==s['stamp_ns'] and i==s['version']==r['frame'] and
                r['state']==s['status'] and bool(r['poses'])==r['ok']==s['ok']
                and sum(r['failure_categories'].values())==r['missing'] and
                (not r['missing'] or not r['ingress']) and s['prior_cells']==0,'unaligned status')
        poses.append(s['measured_pose'][:2])
        if r['why']:
            reasons[r['why'][0]]+=1
        categories=r['failure_categories']
        all_counts.update(categories)
        body.append(r['missing'])
    flags={
        'body_complete':lambda r:r['missing']==0,
        'ingress':lambda r:r['ingress'],
        'locked':lambda r:r['locked'],
        'valid_path':lambda r:r['ok'],
        'never':lambda r:'never' in r['failure_categories'],
        'quality':lambda r:'quality' in r['failure_categories'],
        'current_hard':lambda r:'current_hard' in r['failure_categories'],
        'historical_hard':lambda r:'historical_hard' in r['failure_categories'],
    }
    v={k:[r['frame'] for r in rows if condition(r)] for k,condition in flags.items()}
    upper={}
    for k in sorted(all_counts):
        possible=[r['frame'] for r in rows if set(r['failure_categories'])=={k}]
        upper[k]=dict(frames_without_other_body_gaps=len(possible),ranges=intervals(possible))
    spans=[]
    for start in range(0,len(rows),64):
        prefix=rows[start:start+64]
        spans.append(dict(first=prefix[0]['frame'],last=prefix[-1]['frame'],
            mean_missing=float(np.mean([r['missing'] for r in prefix])),
            min_missing=min(r['missing'] for r in prefix),
            counts={k:sum(test(r) for r in prefix) for k,test in flags.items()}))
    return dict(run=folder.name,capture_sha256=sha256(raw.read_bytes()).hexdigest(),
        frames=len(rows),trajectory_sensor_seconds=(rows[-1]['ns']-rows[0]['ns'])/1e9,
        net_xy_m=dist(poses[0],poses[-1]),xy_polyline_m=sum(dist(a,b) for a,b in zip(poses,poses[1:])),
        status=dict(Counter(r['state'] for r in rows)),first_failure_code=dict(reasons),
        failure_cell_visits=dict(all_counts),events={k:dict(frames=len(a),ranges=intervals(a)) for k,a in v.items()},
        missing_percentiles=np.percentile(body,[0,25,50,75,100]).tolist(),blocks=spans,
        best_evidence=[dict(frame=r['frame'],missing=r['missing'],reasons=r['failure_categories'])
                        for r in rows if r['missing']==min(body)],
        single_cause_upper_bounds=upper,scope='Current hard and quality take precedence over historical labels. '
            'A single-cause upper bound counts only incomplete static bodies without other identified gaps. '
            'It says nothing about connector, roadmap or target success. No change to motion permissions.')


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    print(json.dumps(timeline(parser.parse_args().folder),indent=2,allow_nan=False))
