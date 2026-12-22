"""Generate the offline audit's tabular joins and compact summaries, without new decisions."""
from ledger import *
from native import BOXES
import csv,io
def sheet(name,rows):
    buf=io.StringIO();tab=csv.DictWriter(buf,fieldnames=list(rows[0]),lineterminator='\n')
    tab.writeheader()
    for row in rows:
        tab.writerow({k:json.dumps(v,separators=(',',':')) if isinstance(v,(list,dict,tuple)) else v for k,v in row.items()})
    s=buf.getvalue().encode();p=D/name
    if p.is_file():need(p.read_bytes()==s,'existing table differs')
    else:
        with p.open('xb') as f:f.write(s)
    print(name,len(rows),sha256(s).hexdigest())
def limits(group):
    tot={}
    for tag in BOXES:
        def key(o):return o['g'][tag]['bounds_m']
        lo=min(group,key=lambda o:key(o)[0]);hi=min(group,key=lambda o:key(o)[1])
        tot[tag]=dict(bounds_m=[key(lo)[0],key(hi)[1]],lower_source=[lo['arm'],lo['v']],upper_source=[hi['arm'],hi['v']],
                      upper_witness_face=hi['g'][tag]['face'])
    return tot
def actual(group):
    return dict(n=len(group),kinds=Counter(r['first_command'] for r in group),all_clear=sum(r['g']['full_clear'] for r in group),
        original_ground_samples=sum(r['g']['ground']['original_positions']['probes'] for r in group),
        edge_samples=sum(r['g']['ground']['tyre_edges']['probes'] for r in group),
        primary_coverage=sum(r['g']['ground']['primary_floor_covers'] for r in group),
        max_abs_sample_dz=max(abs(x) for r in group for k in ('original_positions','tyre_edges') for x in r['g']['ground'][k]['dz_m']),
        max_bound_width_m=max(t['g'][k]['bounds_m'][1]-t['g'][k]['bounds_m'][0] for t in group for k in BOXES),
        forward_m=sum(max(r['d'],0.) for r in group),reverse_m=sum(max(-r['d'],0.) for r in group),
        turn_deg=sum(m.degrees(abs(r['w'])) for r in group),minima=limits(group))
def series(group):
    first=group[0];last=group[-1]
    need(all(a['v']+1==b['v'] and a['end']==b['start'] and a['arm']==b['arm'] for a,b in zip(group,group[1:])),'broken sequence')
    return dict(arm=first['arm'],from_v=first['v'],last_source=last['v'],end_feedback=last['v']+1,
        start=first['start'],end=last['end'],commands=''.join(t['first_command'] for t in group),
        net_xy_m=m.dist(first['start'][:2],last['end'][:2]),signed_yaw_deg=m.degrees(sum(t['w'] for t in group)),**actual(group))
def states(r,k):
    z=r[k];t=r['sat'][k]
    return dict(clear=z['full_clear'],base_hit=bool(t['base']),wheel_cylinder=t['cylinder'],body_hit=bool(t['body']),
        padded_hit=bool(t['padded']),primary_floor=z['ground']['primary_floor_covers'],both_floor=z['ground']['both_levels_cover'],
        old_probe_flags=z['ground']['original_positions']['bad'],edge_probe_flags=z['ground']['tyre_edges']['bad'],
        floor_min_dz_m=min(z['ground'][q]['dz_m'][0] for q in ['original_positions','tyre_edges']))
def probe_counts(g):
    def count(s):
        stat=[states(t,s) for t in g]
        return dict(clear=sum(q['clear'] for q in stat),floor_gap=sum(not q['both_floor'] for q in stat),
              cylinder_hit=sum(q['wheel_cylinder']=='intersection' for q in stat),cylinder_unresolved=sum(q['wheel_cylinder']=='unresolved' for q in stat),
              **{k:sum(q[k] for q in stat) for k in ('base_hit','body_hit','padded_hit')})
    return dict(n=len(g),initial=count('initial'),full=count('full'),
           newly_flagged=[p['key'] for p in g if p['initial']['full_clear'] and not p['full']['full_clear']],
           unsupported=[p['key'] for p in g if not p['full']['ground']['both_levels_cover']])
def margins(z):
    return {k+'_'+suffix:val for k in BOXES for suffix,val in zip(['lo_m','hi_m','face'],[*z[k]['bounds_m'],z[k]['face']])}
def main():
    lock()
    hashes={name:digest(D/name) for name in ('ledger.json','surfaces.json','independent.json')}
    l=read(D/'ledger.json');u=read(D/'surfaces.json');i=read(D/'independent.json')
    need(hashes['ledger.json']==u['input_sha256'] and hashes['surfaces.json']==i['surface_sha256'] and
         hashes['independent.json']=='05311b2f50a008c03504929414c41e3b71a2c9eda893d89de582600cba206b4b','audit chain')
    rs=l['intervals'];probes=u['probes'];look={}
    for r,s in zip(rs,u['actual'],strict=True):
        need((r['arm'],r['v'])==(s['arm'],s['v']),'actual order');r['g']=s['checks']
    for p,c in zip(probes,i['straight_probe_sat'],strict=True):
        need((p['key'],p['inverse'])==(c['key'],c['inverse']),'probe order')
        p['sat']=c;look[tuple(p['key']),p['inverse']]=p
    sel=[r for r in rs if r['selection']]
    unique=[r for r in sel if [r['arm'],r['v']]==r['selection']['id']]
    dict0=dict(inputs=hashes,denominator=l['denominator'],actual=actual(sel),collapsed=actual(unique),
        prior_only_some=sum(bool(t['body_prior_only']) for t in sel),no_prior_body=sum(not t['body_in_prior'] for t in sel),
        kinds={k:actual([t for t in sel if t['kind']==k]) for k in ('off_F','off_R','turn')},
        reasons=Counter('+'.join(t['selection']['reason']) for t in sel),spots=[],runs=[],nominal={},by_pair={},by_key={})
    for n,a,b in [('detour',83,98),('probe',83,98),('detour',97,98),('probe',97,98),('detour',899,934),('detour',903,904)]:
        group=[r for r in rs if r['arm']==n and a<=r['v']<=b]
        need(len(group)==b-a+1,'context count')
        dict0['spots'].append(series(group))
    chunks=[]
    for r in sel:
        if not chunks or chunks[-1][-1]['arm']!=r['arm'] or chunks[-1][-1]['v']+1!=r['v']:chunks.append([])
        chunks[-1].append(r)
    dict0['runs']=[series(c) for c in chunks]
    sheets=[]
    for r in rs:
        g=r['g']
        row={k:r[k] for k in ['arm','v','feedback_ns','first_command','word_initial','start','end','d','w','context','selection','ht','odom']}
        row.update({k:r.get(k) for k in ['kind','body','body_in_prior','body_prior_only']})
        row.update(clear=g['full_clear'],floor_coverage=g['ground']['primary_floor_covers'],edge_samples=g['ground']['tyre_edges']['probes'],
            opening_gap_lower=g['opening_disk_gap_lower_m'],**margins(g))
        sheets.append(row)
    sheet('actual.csv',sheets)
    sheet('probes.csv',[dict(key=p['key'],roles=p['roles'],inverse=p['inverse'],start=p['start'],end=p['end'],
            initial=states(p,'initial'),**states(p,'full'),**margins(p['full'])) for p in probes])
    items=[]
    for r in sel:
        for link in r['pairs']:
            a,b=link['A'],link['B']
            obj=dict(arm=r['arm'],v=r['v'],command=r['first_command'],kind=r['kind'],gate=a['gate'],
                    pose_example=link['witness_xyyaw'],angular_error_deg=link['bin_error_deg'],fraction=link['occupied_fraction'],
                    Q=link['nominal_xy'],A=a['key'],A_now=a['score'],A_low=a['low'],A_Q_m=a['to_nominal_front_m'],
                    B=b['key'],B_now=b['score'],B_low=b['low'],B_reason=b['reason'],B_Q_m=b['to_nominal_front_m'],
                    A_grid_delta_m=a['grid_centre_shift_m'],B_grid_delta_m=b['grid_centre_shift_m'],B_s2=link.get('B_s2'))
            for mode in ('grid','metric'):
                for role in ('A','B'):
                    p=look[tuple(link[role]['key']),mode]
                    k=role+'_'+mode
                    obj[k+'_clear']=p['full']['full_clear'];obj[k+'_cylinder']=p['sat']['full']['cylinder']
            items.append(obj)
    sheet('pairs.csv',items)
    dict0.update(pairs=len(items),positive_fraction=sum(q['fraction']>1e-10 for q in items),
         pair_cases=Counter(q['B_reason'] for q in items),primary_probe_count=len({tuple(q[k]) for q in items for k in ['A','B']}),
         all_distinct_probe_count=len(probes)//2)
    for mode in ('grid','metric'):
        dict0['nominal'][mode]={}
        for role in ('A','B','B_s2','AB_union'):
            gg=[t for t in probes if t['inverse']==mode and (role in t['roles'] if role!='AB_union' else bool(set(t['roles'])&{'A','B'}))]
            dict0['nominal'][mode][role]=probe_counts(gg)
        dict0['by_key'][mode]={}
        for reason0 in ('current','history_only','neither'):
            ks={tuple(q['B']) for q in items if q['B_reason']==reason0}
            g=[look[k,mode] for k in sorted(ks)]
            dict0['by_key'][mode][reason0]=probe_counts(g)
        dict0['by_pair'][mode]={}
        for label in ('off_F','off_R','turn','all'):
            gg=[q for q in items if label=='all' or q['kind']==label]
            dict0['by_pair'][mode][label]=Counter(q['B_reason']+('_clear' if q['B_'+mode+'_clear'] else '_flag') for q in gg)
    save(D/'brief.json',dict0)
if __name__=='__main__':main()
