"""Join the signed offline connectivity certificates and the physical trace.
No search is initiated here. Fixed-v380 root and actual root stay separate."""
import csv,json
from math import dist
from plot_common import need,check,HERE,E,digest
G=E/'garage/return_reconnect_detour01'
N=E/'navigation/return_detour_actual01'
def verify(d):
    a=G/'SHA256SUMS';b=N/'final01.sha256'
    check(a,'1fc84ea4d00aee65a4ce779c5addb9c35d5c95420bd7e4a4c3b06206f070cf7b')
    check(b,'6b6e7d9aa9f2f0321e86cade9a0322e371463a289549925378194bad09ebc7d9')
    read=lambda p:json.loads(p.read_bytes())
    z=read(G/'verified01/verified.json');r=read(N/'reconciliation01.json');n=read(N/'result01.json')
    rows=list(csv.DictReader((G/'verified01/timeline.csv').open()))
    need(z['formal_originals']==d['audit_hashes'][str(E/'replay/return_detour_01/ORIGINALS.sha256')] and
         z['formal_reports']==d['audit_hashes'][str(E/'replay/return_detour_01/RESULTS.sha256')] and
         z['recorded_cdr']==r['raw_cdr']==11947 and z['images']==6 and len(rows)==103 and
         r['replayed_return_pages']==len(n['track'])==446 and not any(r['differences'].values()),'signed cohort')
    for t,row in zip(n['track'],d['new_frames'][:-1],strict=True):
        need(t['v']==row['v'] and t['receipt_v']==row['v']+1 and t['status']==row['status']
             and dist(t['actual_pose'],row['pose'])<1e-7 and dist(t['command'],row['command'])<1e-7 and
             t['planned_prior_cells']==row['prior_body_plan'] and t['planned_prior_gates']==row['prior_gate_plan']
             and t['measured']==row['measured'] and not (t['actual_prior_gates'] or t['actual_prior_cells']),
             'independent actual trace v'+str(row['v']))
    for leg,target in zip(n['legs'],[410,482],strict=True):
        need(leg['source']=='measured_hub' and leg['direct'] and leg['undriven_at_issue'] and
             leg['undriven_at_return'] and leg['arrived']==target and leg['termination']=='reached' and
             dist(leg['target'],d['new_frames'][target-301]['pose'])<1e-8,'untraversed direct hubs')
    need([(k['version'],k['full_status'],k['full_pops']) for k in r['compared']]==
         [(380,'no_candidate',391),(410,'no_candidate',399),(482,'verified',7)],'search outcome')
    label={'A':'A','B':'B','C':'D','D':'E','K':'K'}
    for v,q in enumerate(rows,380):
        assert_frame=lambda ok:need(ok,'signed frame '+str(v))
        t=d['new_frames'][v-301]
        assert_frame(int(q['v'])==v and bool(int(q['searches']))==(v in (380,410,482))
            and int(q['full_signed'])==(v==482) and (q['source']=='measured_hub')==(v<482)
            and q['kind']==('new_home' if v==482 else 'prefix_or_reobservation' if v in [380,410] else 'prefix_retained')
            and (t['status']=='revalidated')==(q['kind']=='prefix_retained')
            and t['prior_body_plan']==int(q['actual_prior_body']) and t['prior_gate_plan']==int(q['actual_prior_score']))
        for k,name in label.items():
            cell=d['new_window'][v-379]['cells'][name]
            assert_frame(cell['bits'][1]==q[k+'_direct'] and cell['bits'][5]==q[k+'_fresh'])
            if k=='K':assert_frame(q['K']==('no_score' if cell['scores'][2] is None else 'ok' if cell['scores'][2]>=.65 else 'low'))
        for root in ('current_','fixed_'):
            assert_frame(int(q[root+'connected'])==(v>=454) and q[root+'direct']==('' if v<454 else '0' if v<471 else '1'))
            if v>=454:
                assert_frame(q[root+'K_read']=='False' and all(int(q[root+x])>0 for x in ('ticks','atoms')))
                if v>=471:assert_frame(all(int(q[root+x+'_prior'])==0 for x in ('reader','support','score')))
    need(sum(int(q['searches']) for q in rows[74:102])==0 and int(rows[-1]['actual_prior_score'])==8 and
         int(rows[74]['current_support_prior'])==180 and int(rows[74]['current_score_prior'])==14 and
         all(r['actual_step']==d['new_frames'][r['version']-301]['command'] for r in r['compared']),'delay and scope')
    return dict(files_sha256={str(p):digest(p) for p in [a,b,G/'verified01/timeline.csv',G/'verified01/verified.json',
        N/'reconciliation01.json',N/'result01.json']},labels_to_detour_data=label,
        positions={k:d['restored'][name]['xy'] for k,name in label.items()},first=z['first'],
        verified_trajectory_pages=446,possible_without_query=[454,481],queries=r['compared'],
        untraversed_direct_hubs=[dict(v=l['v'],arrived=l['arrived'],target=l['target'],world_cell=l['cell']) for l in n['legs']],
        rows=rows)
if __name__=='__main__':
    d=json.loads((HERE/'detour_data.json').read_bytes())
    out=verify(d)
    (HERE/'detour_connect.json').write_text(json.dumps(out,separators=(',',':'),allow_nan=False)+'\n')
    print(out['first'])
