"""Inspect Indoor 30_01 at v380 only, with the original v379 Path and sealed
v380 diagnostics. No new route search, controller execution or future HT.
The local geometry checks use direct support / current directional scores.
The production history verdicts are attributed to the signed diagnostic files.
"""
from hashlib import sha256
from math import cos,sin,dist,fsum,hypot,isfinite,pi,remainder,tau
from pathlib import Path
import gzip,json
import numpy as np
from draw import WS,OUT,require
from return_indoor30 import (ROOT,OUTPUT,PACK,PINS,seal,ingest_packets,wire_pose,grid,read_wire,path,
    Mission,near,aligned,touched,S,PRIOR,TICK,sweep,check_read,gates,command,validate_motion,digest,read,save)
from rotation_read import OFF

NAV=WS/'evidence/navigation/return_indoor30_01'
PIN={NAV/'final01.sha256':'3451e089f675e661e80808d6a2a3800db75b5d04f7f250e97a0f8b8b4cd0ae0d',
     OUTPUT:'4dc90c75067b49c2772f8bbb8cfceb75e51278923d642ed59cbdef51444b675a'}
CELLS={(94,-19),(94,-18)}
NAME='indoor30_reason'
def metric(xy):return [round(float(z)*S,8) for z in xy[:2]]
def matches(xs,ys):return len(xs)==len(ys) and all(aligned(a,b) for a,b in zip(xs,ys))
def bind():
    require(all(digest(p)==s for p,s in PIN.items()),'unrecognized sealed files')
    for manifest in ['final01.sha256','inputs.sha256']:
        for row in (NAV/manifest).read_text().splitlines():
            h,name=row.split('  ');require(digest(NAV/name)==h,'changed source '+name)
    a,trace,groups,_=seal()
    require(a['stop']=='rejected_stall' and digest(PACK)==read(OUTPUT)['frame_pack_sha256'],'sealed ledger')
    with gzip.open(PACK) as f:ledger=json.load(f)
    return trace,groups,ledger
def view_cell(q,c,ht,m,v):
    i,j=q[0]-c[0]+120,q[1]-c[1]+120
    present=0<=i<=240 and 0<=j<=240
    flags={key:bool(ht[key][i,j]) for key in ('ph','me','v','ob','hard','fresh','expired')} if present else None
    return dict(v=v,centre_grid=c,window_min_x=c[0]-120,in_window=present,flags=flags,
        raw_h_m=float(ht['h'][i,j]) if present and isfinite(ht['h'][i,j]) else None,
        scored_heads=sum(isfinite(ht['s'+str(k)][i,j]) for k in range(8)) if present else None,
        cumulative_measured=bool(m.me[m.ix(q)]),direct=bool(m.direct[m.ix(q)]),
        veto=bool(m.veto[m.ix(q)]),hard=bool(m.hard[m.ix(q)]))
def decode(trace,groups,ledger):
    m=Mission();history={q:[] for q in CELLS};pages={};raw={}
    for v in range(1,381):
        f=ledger['frames'][v-1];ns=v*TICK
        wanted=groups[v] if v in (379,380) else {'ht':groups[v]['ht']}
        buf,feedback,ids=ingest_packets(wanted,ns,ROOT=ROOT)
        require(f['v']==v and f['ns']==ns and all(f['raw'][k]==z for k,z in ids.items()),'version binding')
        pose=f['pose'];ht,c=grid(buf['ht'],ns,pose);m.ingest(ht,c)
        for q in CELLS:history[q].append(view_cell(q,c,ht,m,v))
        if v not in (379,380):continue
        raw[v]=ids
        require(aligned(wire_pose(buf,v,trace[v-1],feedback),pose),'entity')
        status=read_wire(buf['navigation_status'],'navigation_status',ns)[0]
        act=read_wire(buf['actions'],'actions',ns)[0]
        loc,glob=[path(buf[k],ns) for k in ['path','global_path']]
        require(act['word']==status['word']==f['path_word'] and status['version']==v and
                act['ok']==status['ok']==bool(loc)==bool(glob) and status==trace[v]['source_status'] and
                status['direct']==int(m.direct.sum()) and status['veto']==int(m.veto.sum())
                and status['measured_cells']==int(m.me.sum()) and
                status['plan_ns']==act['plan_ns']==ns==trace[v]['source_plan_ns'] and trace[v]['source_version']==v,
                'source state')
        pages[v]=(pose,loc,glob,status)
    cells=[]
    for q,hist in sorted(history.items()):
        prev,cur=hist[-2:];earlier=[h for h in hist[:-1] if h['in_window']]
        last=earlier[-1]
        require(not prev['in_window'] and prev['window_min_x']==95 and prev['direct'] and
            cur['window_min_x']==94 and cur['in_window'] and not any(cur['flags'].values())
            and not cur['direct'] and not cur['veto'] and not cur['hard'] and not cur['scored_heads']
            and cur['raw_h_m'] is None and cur['cumulative_measured'] and q not in PRIOR and
            last['flags']['me'] and last['direct'],'western column re-entry')
        cells.append(dict(xy=q,world_m=metric(q),in_prior=False,last_in_window=last,previous=prev,current=cur))
    return m,pages,cells,raw

def geom(points,word,ret,m):
    # The subdivisions are the recorded retained-prefix counterfactual, not
    # entity positions. Check each action against the controller limits and
    # the fixed v380 map. Never consume a v381-or-later input.
    current=points[0];seen=set();cum=[];sampled=set();steps=[];margins=[]
    for ix,tick in enumerate(ret['ticks'],1):
        i,ds,da=tick['atom'],*tick['step'];end=tick['p']
        k,s,t=command(current,points,1 if ix==1 else last)
        require(k==i and dist((s,t),(ds,da))<1e-7,'tick phase')
        validate_motion(current,end,ds,da);last=i
        if i not in seen:require(aligned(current,points[i-1]),'ordered start')
        seen.add(i)
        fac=word[i-1];require(fac==('F' if ds>0 else 'R' if ds<0 else '+' if da>0 else '-'),'word')
        body=sweep(current,end);keys=gates(current,end);samples,margin=check_read(keys,m)
        require(all(m.direct[m.ix(q)] for q in body) and near(margin,tick['out_margin'])
            and near(margin,tick['back_margin']),'prefix support and score '+str(ix))
        cum.append(abs(ds));margins.append(margin)
        if i<=14:sampled.update(keys)
        steps.append(dict(atom=i,pose=end,control=tick['step'],body=len(body),gates=len(keys),margin=margin))
        current=end
    require(near(min(margins),ret['cut']['fwd_margin']) and seen==set(range(1,101)) and len(steps)==141
        and aligned(current,points[100]) and near(fsum(cum),ret['cut']['length_m'])
        and all(aligned(points[i],next(t['pose'] for t in reversed(steps) if t['atom']==i)) for i in seen),
        '100 original atoms in 141 counterfactual ticks')
    return steps,fsum(cum),sampled
def fail(points,word,m,diag,retain,recover):
    start,end=points[100:102];i,s,t=command(start,points,101)
    require(i==101 and near(s,-.06) and not t and word[100]=='R','failed old tick')
    first=[start[0]+s*cos(start[2]),start[1]+s*sin(start[2]),start[2]]
    validate_motion(start,first,s,t);validate_motion(first,end,-dist(first[:2],end[:2]),0.)
    stopped=sweep(start,start);hit=sweep(start,first);atom=hit|sweep(first,end)
    missing=lambda cells:{q for q in cells if not m.direct[m.ix(q)]}
    require(not missing(stopped) and missing(hit)==missing(atom)==CELLS,'enter both missing cells')
    keys=gates(start,end);samples,margin=check_read(keys,m)
    require(not CELLS&({k[:2] for k in keys}|set(touched(start,end))) and
        not CELLS&{(x-OFF[k][0],y-OFF[k][1]) for x,y,k,z in keys},'body only')
    old=diag['failure'];track=recover['preceding_tracker']['first_failed'];st=retain['stopped_by']
    require(old['index']==st['atom']==101 and track['index']==142 and track['command']==[s,t]
            and aligned(start,old['pose']) and aligned(start,track['pose']) and aligned(end,st['end'])
            and not old['details']['failed_gates'] and old['all_missing']==list(map(list,sorted(CELLS)))
            and old['details']==track['details'] and old['details']['missing']['outside_prior']==2,
            'archived diagnosis')
    return dict(start=start,end=end,first_tick_end=first,full_step_m=dist(start[:2],end[:2]),first_tick_control=[s,t],
        atom=101,tick=142,missing_xy=sorted(CELLS),missing_m=list(map(metric,sorted(CELLS))),
        first_tick_sweep=sorted(hit),atom_sweep=sorted(atom),previous_stop_sweep=sorted(stopped),
        directional_gates=samples,margin=margin,issued=False)
def run():
    trace,groups,ledger=bind();m,pages,cells,raw=decode(trace,groups,ledger)
    p0,route,g0,n0=pages[379];pose,loc,g1,n1=pages[380]
    require(len(route)==230 and matches(route,ledger['plans']['379']['route']) and aligned(route[1],pose)
        and n0['word'][0]=='F' and not loc and not g1 and n1['status']=='no_candidate' and n1['why'] is None
        and n1['changes']=={'rechecked':7,'withdrawn':2} and n1['stats']['astar_pops']==391
        and near(trace[379]['signed_m'],dist(p0[:2],pose[:2])) and trace[380]['state']=='stopped' and
        not trace[380]['signed_m'] and not trace[380]['turn_rad'],'stop at current pose')
    pts=[pose]+route[2:];word=n0['word'][1:]
    nav={k:read(NAV/(k+'01.json')) for k in ('diagnose','profiles','retain','recover','dormant')}
    diag=nav['diagnose']['rows'][-1];ret=nav['retain']['cases'][-1];prof=nav['profiles']
    require(diag['v']==ret['v']==380 and ret['prior_issued_version']==379 and diag['actual']==ret['actual']==[0.,0.]
        and diag['old_word']==word and diag['previous_trim']==1 and diag['row']==n1
        and ret['cut']['atom']==100 and ret['word']==word[:100] and ret['proof']['ok'] and ret['reverse']['ok']
        and not ret['proof']['prior_checks'] and not ret['reverse']['prior_checks']
        and ret['terrain']==prof['query_states']['380']['terrain']==nav['recover']['terrain'],'same fixed terrain')
    steps,length,keys=geom(pts,word,ret,m)
    failure=fail(pts,word,m,diag,ret,nav['recover'])
    alts=prof['profiles'][1:];ref=alts[0];abbrev=ref['points'];first=ref['first']
    require([q['profile'] for q in alts]==['detour','probe','sensor'] and len(abbrev)==15 and matches(abbrev,pts[:15])
        and first==[.06,0.] and len(keys)==38 and prof['profiles'][0]['points']==[] and
        nav['dormant']['matching']==list(range(301,380)) and nav['dormant']['first_difference']['v']==380,
        'overlap and boundary')
    alt_m=fsum(dist(a[:2],b[:2]) for a,b in zip(abbrev,abbrev[1:]))
    require(all(q['points']==abbrev and q['dispatch']['word']==word[:14] and q['first']==first
        and q['dispatch']['prefix_source']=='measured_hub' and q['physical']['both']
        and q['dispatch']['directional_gates']==38 and q['physical']['outbound']['atoms']==30
        and near(alt_m,q['physical']['outbound']['length_m']) and not q['dispatch']['prior_gates']
        and not q['dispatch']['swept_prior_cells'] and not q['dispatch']['at_final_goal'] for q in alts)
        and aligned(steps[29]['pose'],abbrev[-1]) and steps[29]['atom']==14 and steps[30]['atom']==15,
        '30-tick alternative follows the same prefix')
    changes=prof['query_states']['380']['changes'];edges=[c for c in changes if c['status']=='withdrawn']
    require(len(edges)==2 and len(changes)==9 and all(c['check']['key']==[94,-19] and
        c['check']['reason']=='unknown' for c in edges) and
        all(tuple(c['start'][:2])==tuple(round(p[i]/S) for i in [0,1]) and
            tuple(c['target'][:2])==tuple(round(b[i]/S) for i in [0,1]) for c,p,b in zip(changes,g0,g0[1:])),
        'previous edge rechecks')
    top=nav['recover']['topology'];require(top['limit']==40 and top['closest']==[48.,[120,-24],[72,-24]],'local graph gap')
    actual=dict(last_source=379,last_translation_m=trace[379]['signed_m'],previous_pose=p0,pose=pose,
        v=380,status=n1['status'],next_control=[0.,0.],source_path_empty=True,global_path_empty=True,
        changes=n1['changes'],stats=n1['stats'],reason_field=n1['why'])
    prefix=dict(points=pts[:101],word=word[:100],length_m=length,ticks=141,steps=steps,issued=False,
        source='v379 Path with its last executed first step removed, from v380 measured pose',
        fixed_map=380,atoms=100,endpoint=pts[100])
    alt=dict(points=abbrev,word=word[:14],ticks=30,atoms=14,length_m=alt_m,first=first,
         names=[q['profile'] for q in alts],prefix_source='measured_hub',issued=False,
         shares_first_14_atoms_of_old_prefix=True,endpoint=abbrev[-1],progress_m=ref['progress_m'],
         source='profiles01.json on fixed v380, goal-conditioned options, no post-divergence evidence')
    local={k:[] for k in ['direct','historical_only','veto','prior_only']}
    for i in range(77,236):
        for j in range(-61,6):
            q=(i,j);ix=m.ix(q)
            k='direct' if m.direct[ix] else 'veto' if m.veto[ix] else 'prior_only' if q in PRIOR else 'historical_only' if m.me[ix] else None
            if k:local[k].append(q)
    out=dict(archive=str(ROOT),scope='Indoor 30_01, no HT after v380. Local geometry is independently checked against current direct support and current scores. Historical risk / controller options and topology are from signed offline diagnostics. No prefix was dispatched at v380.',
        resolution_m=S,proof={str(p):digest(p) for p in list(PIN)+[PACK,*PINS]},raw_records=raw,
        ht_through=380,actual=actual,old_prefix=prefix,failure=failure,alternative=alt,cells=cells,edges=edges,
        local_v380=dict(xy_inclusive=[[77,-61],[235,5]],**local),
        topology=dict(nearest_xy=top['closest'][1:],gap_m=top['closest'][0]*S,limit_m=top['limit']*S))
    save(OUT/(NAME+'.json'),out)
    print(length,alt_m,cells,raw[380]['ht'],digest(OUT/(NAME+'.json')))
if __name__=='__main__':run()
