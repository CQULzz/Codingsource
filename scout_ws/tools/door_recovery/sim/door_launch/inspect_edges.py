"""Offline v1..first-rejection replay and failure witnesses. Never publishes proposals."""
from argparse import ArgumentParser
from pathlib import Path
import json
import math
import sys
from history import TICK
from packets import observations, digest
import scout_navigation
from scout_navigation.engine import Engine
from scout_navigation import lattice as T
from scout_navigation.terrain import world

p=ArgumentParser()
p.add_argument('folder',type=Path)
args=p.parse_args()
folder=args.folder
sources=json.loads((folder/'sources.json').read_text())
workspace=Path(scout_navigation.__file__).resolve().parent
changed=[k for k,v in sources.items() if 'src/scout_navigation/scout_navigation/' in k
         and (not (workspace/Path(k).name).exists() or digest(workspace/Path(k).name)!=v)]
nav={r['result']['stamp_ns']:r['result'] for r in map(json.loads,(folder/'audit.jsonl').open())
     if r['topic']=='navigation_status'}
first=json.loads((folder/'first_rejection.json').read_text())
target=first['requested_goal']
opts=dict(prefix_profile=first['prefix_profile']) if 'prefix_profile' in first else {}
e=Engine(','.join(map(str,target)),sim_prior=True,search_profile=first['search_profile'],**opts)
diff=[]
for packet,pose,gear in observations(folder/'rejection_cdr.zip'):
    e.ingest(packet,pose,gear=gear)
    report=e.plan()
    orig=nav[int(packet['ns'])]
    for k in ['word','status','ok','intermediate_target','why','prefix_trials','requested_goal']:
        if json.loads(json.dumps(report.get(k)))!=orig.get(k):
            diff.append([orig['version'],k])
    if int(packet['ns'])==first['stamp_ns']:
        break
m,g=e.mission,e.graph
assert m.ns==first['stamp_ns'] and m.version==first['version']
layer=m.layer
ports=[tuple(a) for a,b in first['prefix_trials']]
heads={}
for xy in sorted(set(k[:2] for k in ports)):
    heads[str(xy)]=dict(admitted=g.sites.get(xy,(None,[]))[1],along_incoming_yaw={c:layer.why((*xy,m.root[2]),c) for c in 'SFR+-'})
witness=[(-9,48),(15,48),(14,48)] if not opts else sorted({tuple(bad['key']) for edge in g.edges.values()
         for bad in edge.get('cluster',{}).get('first_denials',[]) if bad['reason']=='obstacle'})
cells=[dict(grid=cell,world=[v*T.S for v in cell],inside_prior=cell in m.prior,hard=cell in m.hard,
            veto=cell in m.veto,admitted_support=cell in layer.support) for cell in witness]
edges=[]
for (s,t),edge in g.edges.items():
    if not edge['ok']:
        edges.append(dict(start=s,target=t,cluster_denials=edge['cluster']['rejected'],
            denial_witness=edge['cluster']['first_denials'][:1],hybrid=edge['hybrid']))
probe=[]
for c in 'FR+-':
    for k in range(1,41):
        result=layer.replay(m.root,c*k,audit=True)
        if not result['ok']:
            probe.append(dict(action=c,safe_repetitions=k-1,first_denial=result))
            break
    else:
        probe.append(dict(action=c,safe_repetitions=40,first_denial=None))
sites=[]
for xy,hs,_ in g.bootstrap_sites().values():
    progress=math.dist(world(m.root)[:2],target[:2])-math.dist([z*T.S for z in xy],target[:2])
    sites.append(dict(xy=xy,heads=hs,progress_m=progress))
res=dict(scope='Offline replay through first rejection. No contact response or alternative motion executed.',
    changed_navigation_sources=changed,replayed_through=m.ns,pages=m.version,decision_field_mismatches=diff,
    root=m.root,root_world=world(m.root),heading_tests=heads,failed_edges=edges,obstacle_witnesses=cells,root_one_action_tests=probe,
    bootstrap=sites,bootstrap_max_progress_m=max((x['progress_m'] for x in sites),default=None))
print(json.dumps(res,indent=2,allow_nan=False))
