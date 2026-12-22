"""Read-only per-topic inventory for the old Frontier 390-frame archive."""
from collections import Counter, defaultdict
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[3]
TRIAL=Path('/mnt/data/scout_research_20261219/sim77/frontier01')
ARMS=('frontier_nearest_ticks','pair_path_ticks')
N=390

def inventory(folder):
    rows=defaultdict(Counter)
    with (folder/'audit.jsonl').open() as f:
        for line in f:
            e=json.loads(line); topic=e['topic']; value=e.get('result',e)
            stamp=value.get('stamp_ns')
            if stamp is None and isinstance(value.get('source_status'),dict): stamp=value['source_status'].get('stamp_ns')
            version=None if stamp is None else stamp//100000000
            rows[topic][version]+=1
    def versions(topic): return sorted(k for k in rows[topic] if k is not None and 1<=k<=N)
    summary={}
    for topic,c in rows.items():
        vs=versions(topic)
        summary[topic]=dict(total=sum(c.values()),timed=len(vs),versions=vs,
                            missing=[v for v in range(1,N+1) if v not in c],
                            duplicate_versions={str(v):n for v,n in c.items() if v is not None and 1<=v<=N and n>1})
    return summary

def main():
    out={}
    for arm in ARMS:
        d=inventory(TRIAL/arm)
        out[arm]=dict(topics=d,checks={
            'navigation_status_versions':d.get('navigation_status',{}).get('versions',[])==list(range(1,N)),
            'odom_versions':d.get('odom',{}).get('versions',[])==list(range(1,N+1)),
            'points_versions':d.get('points',{}).get('versions',[])==list(range(1,N+1)),
            'ht_missing':[v for v in range(1,N+1) if v not in d.get('ht',{}).get('versions',[])],
        })
    print(json.dumps(dict(scope='Audit inventory only. A topic count is not an independent HT or safety proof.',arms=out),indent=2))
if __name__=='__main__': main()
