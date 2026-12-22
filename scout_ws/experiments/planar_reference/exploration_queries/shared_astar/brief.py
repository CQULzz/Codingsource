"""Compact, deterministic handoff from the paired comparison."""
from pathlib import Path
from hashlib import sha256
import json
import os
import sys

assert __debug__ and os.nice(0)>=15
d=Path(__file__).resolve().parents[4]/'evidence/garage/planar_reference_01/exploration_queries_01/shared_astar_01'
b=(d/'summary.json').read_bytes()
h=sha256(b).hexdigest()
assert h=='f4521430b14b0c86495fe2037c678bff59d69defe4c274d5bd0bf1f5ed2d1750'
s=json.loads(b)
out=dict(summary_sha256=h,units='CPU and wall in ns, [pose count, per-page unique XY count]',
         methods='fixed historical nominations. No alternative dispatch and no independent end-to-end maintenance for alternatives.',
         pages={},groups={},proof=dict(outgoing_actions=sum(p['checked_arcs'] for p in s['pages'].values()),
             completed=sum(p['paired']['shared_astar']['verified'][0] for p in s['pages'].values()),
             cut_cpu_ns=sum(p['audit_clock']['cpu_ns'] for p in s['pages'].values())))
for k,p in s['pages'].items():
    a=p['paired']['shared_astar']
    out['pages'][k]=dict(verified=a['verified'],eligible=a['eligible'],stops=a['exclusion'],budget_indices=a['cap_hits'],
        additional_vs_grid=p['pairs']['full_grid__shared_astar']['eligible']['right'],
        lost_vs_grid=p['pairs']['full_grid__shared_astar']['eligible']['left'],
        additional_vs_roadmap=p['pairs']['roadmap__shared_astar']['eligible']['right'],
        lost_vs_roadmap=p['pairs']['roadmap__shared_astar']['eligible']['left'],
        already_closed=a['previous_closed_targets'],rekey_cpu_ns=a['rekey']['cpu_ns'],
        MPQ_cpu_ns={m:u['costs']['MPQ']['cpu_ns'] for m,u in p['paired'].items()})
for k,g in s['groups'].items():
    x=dict(methods={},shared_setup=g['MP'],original_ingest=g['history']['ingest'],original_refresh=g['history']['refresh'],
           matched_verified_vs_shared={q:z['verified'] for q,z in g['pairs'].items() if q.endswith('__shared_astar')})
    for method,a in g['paired'].items():
        x['methods'][method]=dict(**{w:a[w] for w in ('nominated','queried','verified','eligible','exclusion','direct_pops')},
             Q=a['costs']['Q'],Q_with_setup=a['costs']['Q_with_setup'],MPQ=a['costs']['MPQ'],
             first_execution_Q=g['first'][method]['costs']['Q'])
    out['groups'][k]=x
payload=(json.dumps(out,sort_keys=True,indent=1)+'\n').encode()
if sys.argv[1:]==['--emit']:
    with (d/'brief.json').open('xb') as out_file:out_file.write(payload)
else:assert (d/'brief.json').read_bytes()==payload
print('brief.json',sha256(payload).hexdigest())
