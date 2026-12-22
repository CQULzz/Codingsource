"""Compact handoff from the six sealed comparisons. No original observations or planner imports."""
import argparse
import csv
import io
import json
import os
from pathlib import Path
from hashlib import sha256
from collections import Counter

if not __debug__:
    raise RuntimeError('assertions required')
assert os.nice(0)>=15
out=Path(__file__).resolve().parents[3]/'evidence/garage/planar_reference_01/exploration_queries_01'
b=(out/'summary.json').read_bytes()
h=sha256(b).hexdigest()
assert h=='6e470eb87c3f6d5cc0f446329b027266321bb7e3d044a8646d9f314cd5771d9e'
s=json.loads(b)
methods=('roadmap','driven_only','full_grid','direct_hybrid')
rows=[]
brief=dict(summary_sha256=h,protocol=s['registration'],cold=s['cold_sha256'],four=s['four_sha256'],
    scope='off-policy historical menus, 6 pages, 44 nominations per method, 40 actual queries per method, no alternative dispatch',
    groups={},original_execution=s['original_execution'],pages={},
    shared_exact_followup='worth preregistering for computational claims, not run in the four methods',
    accounting='MPQ is a subtotal. M contains refresh and old-arc audits, P is the shared original menu, Q is plan() including final stop replay. CPU in ns. No actual alternative history.')
for case in ('indoor391','tunnel120'):
    g=s['groups'][case]
    hist=s['prefixes'][case]['history']
    brief['groups'][case]=dict(original_ingest_cpu_ns=hist['ingest']['cpu_ns'],original_refresh_cpu_ns=hist['refresh']['cpu_ns'],
        original_nomination_cpu_ns=g['shared']['P']['cpu_ns'],methods={},roadmap_vs_full_grid={})
    for k in methods:
        t=g['methods'][k]
        costs=t['costs']
        a={j:t['stages'][j] for j in ('nominated','queried','verified','policy_first','service','single_eligible')}
        a.update(reasons=t['classification'],Q=costs['Q'],MPQ=costs['MPQ'],
            reused_edges=t['reused_edges'],reusing_queries=t['reuse_count'],via_measured_undriven=t['via_measured_undriven'])
        if case=='indoor391':
            a['fixed_history_accounting_only_cpu_ns']=hist['ingest']['cpu_ns']+g['shared']['P']['cpu_ns']+costs['Q']['cpu_ns']
        brief['groups'][case]['methods'][k]=a
    brief['groups'][case]['roadmap_vs_full_grid']=g['paired']['roadmap__full_grid']['verified']
for name,p in sorted(s['pages'].items(),key=lambda item:item[1]['v']):
    cc=p['common']
    hist=cc['history_since_previous_fresh_inclusive_of_this_page']
    cond=p['posthoc_necessary_conditions']
    lost=p['lost_in_ablation']
    assert all(x['measured_undriven'] and x['driven_status']=='no_candidate' for x in lost)
    only=[x['index'] for x in lost if cond[x['index']]['no_possible_driven_last_link']]
    raw=json.loads((out/s['four']/(name+'.json')).read_bytes())['arms']
    cs=Counter(why for r in raw['roadmap']['rows'] for why in r.get('causes',()))
    brief['pages'][name]=dict(original_choice=p['original_choice_index'],raw_counts=p['batch_sizes'],
        lost_in_ablation=[x['index'] for x in lost],lost_last_link_impossible=only,
        original_overlapping_diagnostic_labels=dict(cs),minimum_translation_plus_ack_ticks=min(t['minimum_ticks_translation_and_ack'] for t in cond),
        grid_only_eligible=p['paired']['roadmap__full_grid']['single_eligible']['right_only'],
        roadmap_only_eligible=p['paired']['roadmap__full_grid']['single_eligible']['left_only'],
        eligible_vs_direct_hybrid=p['paired']['roadmap__direct_hybrid']['single_eligible']['left_only'])
    for k in methods:
        z=p['methods'][k]
        row=dict(page=name,method=k)
        for step,q in z['stages'].items():
            for j,w in q.items():row[step+'_'+j]=w
        row.update(status=json.dumps(z['raw_status'],sort_keys=True),**z['expansion'],**z['meter_sum'],
                   reused_edges=z['inherited_route_edges'],queries_reusing_edges=len(z['inheriting_queries']),
                   previous_fresh_exclusive=hist['first']-1,previous_to_current_ingest_cpu_ns=hist['ingest']['cpu_ns'],
                   previous_to_current_refresh_cpu_ns=hist['refresh']['cpu_ns'],old_count=hist['rechecked'],
                   old_valid=hist['valid'],old_cpu_ns=hist['old_arcs']['cpu_ns'],original_map_ms=cc['recorded_map_ms'],
                   original_plan_ms=cc['recorded_plan_ms'],original_follow_count=cc['follow_count'])
        for group,keys in [(cc,['M','refresh','P','original_follow']),(z['costs'],['first','later','solved','failed','Q','MPQ','score_time','validation'])]:
            for tag in keys:
                for code,number in group[tag].items():row[tag+'_'+code]=number
        for denom,part in z['costs']['averages'].items():
            for tag in ('Q','MP','MPQ'):
                row[tag+'_cpu_ns_per_'+denom]=part[tag]['cpu_ns']
        rows.append(row)
assert len(rows)==24
stream=io.StringIO()
writer=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
writer.writeheader()
writer.writerows(rows)
parser=argparse.ArgumentParser()
parser.add_argument('--emit',action='store_true')
args=parser.parse_args()
for filename,data in [('pages.csv',stream.getvalue().encode()),('brief.json',(json.dumps(brief,indent=1,sort_keys=True)+'\n').encode())]:
    if args.emit:
        with (out/filename).open('xb') as f:f.write(data)
    else:assert (out/filename).read_bytes()==data
    print(filename,sha256(data).hexdigest())
