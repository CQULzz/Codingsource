"""Compare only registered, independently checked, fully released v31b Indoor arms."""
from collections import Counter
from datetime import datetime
from pathlib import Path
import json,sys
from draw import WS,OUT,require
from indoor391_v31b_run import ARMS,ROOT,REF,PIN,run,write,digest

CAT=WS/'evidence/exploration/tare_handoff/four391_v31b.json'
NAME='indoor391_v31b_four'
SOURCES={}


def source(p):
    k=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
    SOURCES[k]=digest(p)
    with p.open('rb') as stream:return [json.loads(s) for s in stream] if p.suffix=='.jsonl' else json.load(stream)


def native(root,frames):
    d=root/'bridge/evidence/tare'/root.name
    geom=[{} for _ in frames]
    for q in source(d/'native.jsonl'):
        k=q['event']
        if k in ('way_point','local_path','global_path','exploration_finish'):
            geom[q['index']-1][k]=q.get('xyz',q.get('data'))
    track=[]
    for event,f,g in zip(source(d/'decisions.jsonl'),frames,geom,strict=True):
        if not f['outgoing']:continue
        t=event['tare'];cmd=f['outgoing']
        track.append(dict(original_ht_odom=(f['ht_sha256'],f['odom_sha256']),cloud=f['cloud_sha256'],
            pose=f['pose'],native_geometry=g,path=event['path'],control=(cmd['ds'],cmd['da']),
            live_proposal=[t[k] for k in ('source_frame','valid_through','state','reset','goal')]))
    return track


def compare():
    cat=source(CAT);rel=source(REF/'final_release.json')
    reg=source(REF/'four391_comparison.json');modes=list(ARMS)
    require(digest(CAT)==reg['catalog_sha256']==PIN and reg['protocol']==cat['protocol'] and
        reg['experiment']==cat['experiment'] and reg['complete'] and reg['same_initial_measurement'] and
        reg['registered_order'] and not reg['problems'] and rel['GPU_use_released'] and
        rel['owned_simulations_running']==0 and rel['order']==reg['protocol']['order']==modes and
        reg['protocol']['primary']=='direct_measured_world_xy_trapezoid_m2_s','registered four-arm result')
    arms={};first=None;end_ns=0;histories={};totals={};fresh=[]
    for i,k in enumerate(modes):
        r=reg['reports'][k];p=ROOT/ARMS[k];a=source(OUT/('indoor391_v31b_'+k+'.json'))
        q=source(REF/('indoor391_'+k+'_lifecycle.json'));release=rel['checked_arms'][i]
        require(release['mode']==q['mode']==k and r['root']==a['source']==q['root']==str(p) and
            release['launch_rc']==q['launch_rc']==0 and release['wrapper_rc']==q['wrapper_rc']==int(i<3)
            and release['release']==r['released_at']==q['release_at'] and r['first_wall_ns']>end_ns
            and q['locked'] and not q['motion_after_terminal'] and
            q['matched_raw_packets']==782 and q['feedback_events']==785 and q['frames']==391 and q['intervals']==390
            and not q['flagged_intervals'] and all(digest(REF/name)==h for name,h in q['inputs'].items()),
            k+' closure')
        end_ns=datetime.fromisoformat(r['released_at']).timestamp()*1.e9
        for name,h in a['hashes'].items():
            require(digest(WS/name)==h,'changed raw input '+name)
        f=a['frames'];met=a['metrics'];u=r['metrics'];init=f[0]
        require(len(f)==391 and all(x['v']==j+1 and x['t_s']==j/10 for j,x in enumerate(f)) and
            f[-1]['outgoing'] is None and sum(bool(x['outgoing']) for x in f)==390 and u['complete'] and
            [x['cells'] for x in f]==r['observations']['cell_counts'] and all(abs(met[z]-u[z])<1.e-7
            for z in ('last_m2','integral_m2_s','distance_m','rotation_rad','reverse_m')),'independent metrics')
        binding={key:init[key] for key in ('pose','ht_sha256','cloud_sha256','odom_sha256')}
        if first is None:first=binding
        require(first==binding and digest(p/'feedback/gazebo_mesh.f64')==cat['protocol']['mesh_sha256'],
                'initial observation and world')
        d2=sum(x['cells']+y['cells'] for x,y in zip(f,f[1:]))
        require(d2==u['twice_cell_sum'],'exact trapezoidal integral')
        totals[k]=dict(twice_sum=d2,final_cells=f[-1]['cells'],end_m2=f[-1]['cells']/625,
            integral=d2/12500,metres=met['distance_m'],reverse=met['reverse_m'],first=met['first_translation'],
            body_out=met['first_whole_body_out'],last_incoming_prior=met['last_prior_support'],
            terminal_position=f[-1]['pose'],terminal_approved=f[-1]['ok'],wrapper_rc=release['wrapper_rc'])
        if i<3:
            histories[k]=native(p,f)
            require(release['native_exit']==a['shutdown'] and a['shutdown']['all_reaped'] and
                a['shutdown']['codes']==dict(terrain=-6,extended=-6,native=0),'upstream exit')
        else:
            trail=source(p/'feedback/trajectory.jsonl')
            for d in a['dispatches']:
                n=trail[d['v']]['source_status'];c=n['exploration_choice']
                require(c['continuation']=='none' and c['next_goal'] is None and n['successor'] is None,
                        'do not imply successor execution')
                fresh.append(dict(**d,ticks=c['control_ticks'],tried=n['continuation_trials'],
                             verified=n['verified_continuations'],in_budget=c['route_audit']['verified_in_budget']))
            require([d['arrival_v'] for d in fresh]==[22,85,196,314,None] and
                not a['successors'] and all(x['outgoing']['kind']=='reverse' for x in f[331:-1]),'Scout tail')
        arms[k]=a
    deltas={};fork={}
    for key,c in reg['contrasts'].items():
        x,y=key.split(' minus ');left,right=totals[x],totals[y]
        diff=dict(integral_m2_s=(left['twice_sum']-right['twice_sum'])/12500,
                  last_m2=(left['final_cells']-right['final_cells'])/625)
        require(diff==c,'registered metric difference')
        deltas[key]=diff
        if key not in reg['mechanism']:continue
        f1,f2=histories[x],histories[y]
        firsts={k:next((v for v,(a,b) in enumerate(zip(f1,f2,strict=True),1) if a[k]!=b[k]),None) for k in f1[0]}
        regm=reg['mechanism'][key]
        require(firsts==regm['first_difference_version'] and firsts['native_geometry']<firsts['control']
            and not regm['matched_control_fork'],'upstream distinction')
        v=firsts['native_geometry'];s,t=f1[v-1]['native_geometry'],f2[v-1]['native_geometry']
        fork[key]=dict(firsts=firsts,raw_different_fields=[q for q in s if s[q]!=t[q]])
    rank={k:sorted(totals,key=lambda name:-totals[name][k]) for k in ('integral','end_m2')}
    equal_to=next(i for i,(a,b) in enumerate(zip(arms[modes[0]]['frames'],arms[modes[2]]['frames'])) if a['cells']!=b['cells'])
    summary=dict(input_sha256=SOURCES,scope='Four registered single runs. No clean TARE mechanism fork. No repeated samples.',
        arm_order=modes,initial_identical=first,all_released=True,all_terminal_locked=True,totals=totals,
        ranking=rank,registered_differences=deltas,mechanism=fork,scout_dispatches=fresh,
        refresh_and_first_equal_area_through_v=equal_to)
    write(OUT/(NAME+'.json'),summary)
    return summary,arms


if __name__=='__main__':
    if '--recheck' in sys.argv:
        for key in ARMS:run(key)
    summary,arms=compare()
    print(summary['ranking'],summary['mechanism'],summary['refresh_and_first_equal_area_through_v'])
