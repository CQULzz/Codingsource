"""One small handoff file for the published positive-gear example. No synthesized motion."""
from fixed_centre import version,D2,read,D,digest,need,save,m
def main():
    version()
    need(digest(D2/'matching.json')=='fe8d035d383b3f3acb0839a034974c1e009fce2f6615bc7fbe8caae216fac658','match')
    z=read(D2/'matching.json');y=read(D/'surfaces.json');x=read(D/'ledger.json')
    source=next(r for r in z['observations'] if r['arm']=='detour' and r['v']==903 and r['scope']=='source')
    g=z['geometry']
    actual=[r for r in x['intervals'] if r['arm']=='detour' and r['v'] in [903,904]]
    series=[r['checks'] for r in y['actual'] if r['arm']=='detour' and r['v'] in [903,904]]
    first=actual[0];p=first['start']
    q=[p[0]+.4825*m.cos(p[2]),p[1]+.4825*m.sin(p[2])]
    real=dict(role='recorded_903_904',real=True,start_xyyaw=p,end_actual_xyyaw=actual[-1]['end'],distance_m=sum(r['d'] for r in actual),
        raw_key=source['L']['q'],raw_score=source['L']['s'],heading_deg=m.degrees(p[2]),wheels='clear_by_outer_boxes',
        minimum_xy_m={k:[min(c[k]['bounds_m'][i] for c in series) for i in [0,1]] for k in ['base','wheel_boxes','body','padded']},
        nearest_padded=series[0]['padded']['xy_vehicle_obstacle'],face=series[0]['padded']['face'])
    rows=[real]
    def add(label,key,s,geo):
        t=geo['full']
        rows.append(dict(role=label,real=False,start_xyyaw=geo['start'],raw_key=key,raw_score=s,
          heading_deg=m.degrees(geo['start'][2]),distance_m=geo['step_m'],wheels=t['cylinder'],
          initial_wheel=geo['initial']['wheel_details'],minimum_xy_m=t['slab_bounds_m'],faces=t['intersections']))
    for label in ('L','U'):
        j=source[label];add('keep_C_'+label,j['q'],j['s'],g[j['centre']])
    for j in z['published']:
        if j['v']==903 and j['q'][:2]==[88,395]:add('keep_B_s'+str(j['q'][2]),j['q'],j['s'],g[j['inverse_grid']])
    need(len(rows)==5 and all((a['start_xyyaw'][:2]==p[:2]) for a in rows[:3]),'centre changed')
    save(D2/'figure.json',dict(origin='detour02, action sources 903–904, map in metres, yaw radians',source_ht=source['source'],
        recorded_source_poses=[r['start'] for r in actual],Q_actual_heading_mapping=q,vehicle=y['geometry'],
        obstacle_segment_xy=[[2.7088,14.79743],[2.7088,15.79743]],original_faces=[10424,10425],rows=rows,
        caveat='Only row one moved. Four hypothetical headings are channel centres, training used yaw jitter ±22.5°. Positive gear only.'))
if __name__=='__main__':main()
