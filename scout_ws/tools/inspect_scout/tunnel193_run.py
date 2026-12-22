"""Replay sealed Tunnel193 CDR bytes and readbacks, never issue a command or replan."""
from collections import Counter
from hashlib import sha256
from itertools import combinations
from math import cos, sin, dist, hypot, fsum, pi, degrees, remainder, tau
from pathlib import Path
from zipfile import ZipFile
import json, sys
import numpy as np
from draw import WS, OUT, require
from door_run import digest, aligned
from indoor391_map import read_wire
from sensor_run import command
from tunnel120_run import grid, distance

BASE=Path('/mnt/data/scout_research_20261219/sim77_four_v32')
NAV=WS/'evidence/navigation/long_pair01'
PIN='b92c5868e3674671507cdffe7105fcc83ca66c9aeed21ce7a6b1addfabcc2610'
ARMS=('baseline','repair','direct_hybrid','full_grid')
GOAL=[-7.68,2.88,-pi/4]
NS=100_000_000
HASHES={}


def hashfile(p):
    k=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
    if k not in HASHES:HASHES[k]=digest(p)
    return HASHES[k]


def load(p):
    hashfile(p)
    with p.open('rb') as f:
        return [json.loads(x) for x in f] if p.suffix=='.jsonl' else json.load(f)


def write(p,obj):
    p.write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,indent=1)+'\n')


def routines():
    p=NAV.parent/'four77_v32/seal.json'
    require(hashfile(p)==PIN,'wrong seal')
    seal=load(p)
    for file in ('motion.py','lattice.py'):
        key='scout_navigation/lib/python3.10/site-packages/scout_navigation/'+file
        require(hashfile(WS/'src/scout_navigation/scout_navigation'/file)==seal['installed'][key],'geometry version')
    sys.path.insert(0,str(WS/'src/scout_navigation'))
    from scout_navigation import motion
    sys.path.pop(0)
    return motion


def within(x,y):
    # All four corners lie within radius 3 m. Integer centimetres avoid rounding at the boundary.
    return (4*abs(x)+2)**2+(4*abs(y)+2)**2<=300**2


def raw(z,r):
    data=z.read(r['name'])
    require(sha256(data).hexdigest()==r['sha256'] and len(data)==r.get('bytes',len(data)),'CDR digest')
    return data


def measure(pose):
    return dict(centre_m=hypot(*pose[:2]),body_m=distance(pose,.465,.35),envelope_m=distance(pose,.485,.37))


def classify(d,a):
    return 'forward' if d>0 else 'reverse' if d<0 else 'left' if a>0 else 'right' if a<0 else 'stop'


def read_arm(key,ref,exitlog,m):
    p=BASE/f'tunnel193_{key}_pair01'
    cp=BASE/(p.name+'_consumer')
    def doc(n):return load(p/(n+'.json'))
    cfg=doc('protocol');rel=doc('released');h=doc('history');sw=doc('sweep')
    result=doc('result');val=doc('validated');dual=doc('consumer_audit')
    require(hashfile(p/'seal.json')==PIN==cfg['seal'] and cfg['resolved']==doc('seal')['cases']['tunnel193/'+key]
            and cfg['mission_origin']==[0,0,0] and cfg['goal']==GOAL and cfg['consumer']==str(cp)
            and cfg['case']=='tunnel193' and cfg['domain']==77 and cfg['limit']==16384 and cfg['arm']==key
            and doc('cmd')==cfg['resolved']['cmd']+['record:='+str(p/'audit.jsonl')],'frozen protocol')
    require(exitlog['accepted'] and exitlog['audit'] and exitlog['release_sha256']==hashfile(p/'released.json')
            and len(rel['confirmed_pids'])==5 and rel['confirmed_pids']==exitlog['exit_check']['confirmed_pids']
            and rel['GPU_use_released'] and not rel['owned_simulations_running'] and not result['rc']
            and set(result['max_publishers'].values())=={1} and val['within_limit'],'closure')
    require(all(hashfile(p/f)==v for f,v in {**h['sha256'],**ref['evidence']}.items())
            and hashfile(p/'trajectory.jsonl')==hashfile(p/'feedback/trajectory.jsonl')==sw['trajectory_sha256']
            ==ref['trajectory_sha']==dual['trajectory_sha256'] and sw['ok']
            and hashfile(p/'feedback/gazebo_mesh.f64')==sw['mesh_sha256'],'input hash')
    traj=load(p/'trajectory.jsonl'); rec=[q['result'] for q in load(p/'receipts.jsonl')]; n=len(rec)
    meta=doc('rejection_cdr'); joined=load(cp/'consumer_cdr.json');wire=doc('wire')
    ix=doc('wire_index');wirecheck=doc('wire_check')
    require(n+1==len(traj)==sw['poses']==result['readbacks']==dual['readbacks'] and
            n==h['reports']==result['reports']==val['reports']==ref['reports']==dual['executed']==len(ix)
            and h['all_reports_replayable'] and not any(h[k] for k in ('conflicting_receipt_ns',
                'motion_without_matching_approval_ns','missing_observation_for_report_ns','missing_entity_for_report_ns'))
            and h['unacknowledged_entity_ns']==wire['incomplete']==[(n+1)*NS] and
            not(wire['pair_errors'] or wire['dropped']) and wirecheck['all_executor_receipts_matched']
            and n==wirecheck['matched_both'] and wire['sha256']==hashfile(p/'wire.zip')==wirecheck['wire_zip_sha256']
            and dual['complete'] and dual['matched_packets']==val['matched_packets']==2*n and
            dual['observer']['unpaired_readback_odom_only'] and not any(dual['timing_warnings'].values()),'coverage')
    for folder,stem,who,obj in ((p,'rejection_cdr','observer',meta),(cp,'consumer_cdr','planner',joined)):
        a=dual[who]
        require(hashfile(folder/(stem+'.zip'))==a['archive_sha256']==obj['sha256'] and
                hashfile(folder/(stem+'.json'))==a['index_sha256'] and n==a['pairs']==len(obj['frames'])==
                a['coverage_receipts_checked'] and not a['unexecuted_final_pair'],'raw archive')
    # Allocate a fixed workspace independent of any future pose or map.
    o=400;size=(2*o+1,)*2
    world={k:np.zeros(size,dtype=bool) for k in ('hard','veto','direct','seen','driven')}
    old=[];wp=0;frames=[];prev=None;all_sweeps=[];focus=None
    with ZipFile(p/'wire.zip') as z,ZipFile(p/'rejection_cdr.zip') as obs,ZipFile(cp/'consumer_cdr.zip') as cons:
        require(len(z.namelist())==2*n+2 and len(obs.namelist())==len(cons.namelist())==2*n,'archive entries')
        for v,(t,b,r) in enumerate(zip(traj[:-1],traj[1:],rec,strict=True),1):
            ns=v*NS;pose=t['odom_xyyaw'];after=b['odom_xyyaw'];d,w=b['signed_m'],b['turn_rad']
            work=r['action_work']; tag=key+' v'+str(v)
            require(ns==t['stamp_ns']==r['stamp_ns']==r['plan_ns']==r['map_ns']==b['source_plan_ns']==b['nav_ack_ns']
                    and b['stamp_ns']==ns+NS and b['source_version']==v==r['version'] and b['source_status']==r
                    and r['search_profile']==key and r['requested_goal']==GOAL and aligned(pose,r['measured_pose'])
                    and aligned(pose,[t['x'],t['y'],t['yaw']]) and aligned(after,[b['x'],b['y'],b['yaw']])
                    and aligned(after,[pose[0]+d*cos(pose[2]),pose[1]+d*sin(pose[2]),pose[2]+w])
                    and not(d and w) and r['ok'] and 0<=work['maintenance_fresh']<=work['maintenance']<=
                    work['requests']<=work['limit']==16384 and work['maintenance_fresh']<=work['fresh']<=work['requests'],
                    tag+' entity, approval or budget')
            arow=ix[str(ns)];status,text=read_wire(raw(z,arow['navigation_status']),'navigation_status',ns)
            path=[[x,y,h] for x,y,_,h in read_wire(raw(z,arow['path']),'path',ns)[0]]
            require(status==r and arow['navigation_status']['matches_executor'] and
                    sha256(text.encode()).hexdigest()==arow['navigation_status']['utf8_sha256']
                    and len(path)==len(r['word'])+1==r['path_poses']==arow['path']['poses'] and aligned(path[0],pose)
                    and aligned(path[-1],r['planned_end']) and abs(fsum(dist(x[:2],y[:2]) for x,y in
                    zip(path,path[1:]))-r['path_m'])<5.1e-6,tag+' Path')
            if path!=old or t['state']!='tracking':wp=int(len(path)>1)
            old=path;wp,ds,da=command(pose,path,wp)
            require(dist([ds,da],[d,w])<1.e-7,tag+' Path follower')
            pair=meta['frames'][str(ns)]
            for k in ('/scout/ht','/scout/odom'):
                ref2=joined['frames'][str(ns)][k]
                blob=raw(obs,pair[k])
                require(blob==raw(cons,ref2) and ns==ref2['stamp_ns'],tag+' CDR pair')
                if v==n:require(blob==z.read('last/'+pair[k]['name']),tag+' wire tail')
                if k.endswith('ht'):a,(cx,cy)=grid(blob,ns,pose)
                else:
                    od=read_wire(blob,'odom',ns)[0]
                    require(aligned([*od['xyz'][:2],od['yaw']],pose),tag+' odom')
            require(max(abs(cx),abs(cy))<=o-120,tag+' grid extent')
            sl=np.s_[o+cx-120:o+cx+121,o+cy-120:o+cy+121]
            world['seen'][sl]|=a['me'];world['hard'][sl]|=a['hard']
            world['veto'][sl]&=~a['fresh'];world['veto'][sl]|=a['ob']|world['hard'][sl]
            world['direct'][sl]=a['me']&~world['veto'][sl]
            incoming=m.measured_sweep(prev,pose);prev=pose;all_sweeps.append(incoming)
            xx,yy=np.asarray(list(incoming)).T
            q=(xx+o,yy+o); world['driven'][q]=True
            direct=world['direct'][q];nme=int(direct.sum());prior=int(np.count_nonzero(within(xx,yy)&~direct&~world['veto'][q]))
            require(len(incoming)==r['executed_support_cells']==nme+prior and prior==r['executed_prior_cells']
                    and nme==r['executed_measured_cells'] and not (r['executed_unsupported_cells'] or
                    r['executed_hard_cells']) and not world['hard'][q].any(),tag+' incoming sweep')
            require(int(world['seen'].sum())==r['measured_cells'] and int(world['direct'].sum())==r['direct']
                    and r['directional_gates']==r['prior_gates']+r['scored_gates'] and
                    not (r['swept_unsupported_cells'] or r['swept_hard_cells']),tag+' map count')
            # Independently check the outgoing executed step on its source map.
            cells,gates=m.geometry((0.,0.),(*pose,0),(d,w))
            op=0;og=0
            for x,y in cells:
                if not world['direct'][x+o,y+o]:
                    require(within(x,y) and not world['veto'][x+o,y+o],tag+' outgoing unsupported')
                    op+=1
            for x,y,k,z0 in gates:
                i,j=x-cx+120,y-cy+120
                require(0<=i<241 and 0<=j<241,'reader outside page')
                score=float(a['s'+str(k)][i,j])
                if not np.isfinite(score):
                    require(within(x,y) and within(*m.centre((x,y,k,z0))),tag+' no direction score')
                    og+=1
                else:require(score>=z0/100,tag+' direction below threshold')
            f=dict(v=v,pose=pose,after=after,command=[d,w],mode=classify(d,w),state=b['state'],
                   ht=pair['/scout/ht']['sha256'],odom=pair['/scout/odom']['sha256'],cloud=t['cloud_sha256'],
                   path=arow['path']['sha256'],word=r['word'],goal=r.get('intermediate_target') or r.get('final_goal'),
                   status=r['status'],requested=work['requests'],maintenance=work['maintenance'],fresh=work['fresh'],
                   maintenance_fresh=work['maintenance_fresh'],incoming_prior=prior,incoming_cells=len(incoming),
                   outgoing_prior=op,outgoing_cells=len(cells),outgoing_prior_gates=og,outgoing_gates=len(gates),
                   plan_gates=r['directional_gates'],plan_prior_gates=r['prior_gates'],plan_prior=r['swept_prior_cells'],
                   at_goal=r.get('at_final_goal'),cells=r['measured_cells'],**measure(pose))
            if v in (28,131,179):f['path_xyyaw']=path
            if key=='baseline' and v==131:
                focus=(a,cx,cy,world['driven'].copy(),world['direct'].copy(),o)
            frames.append(f)
    end=traj[-1]['odom_xyyaw']
    require(val['success']==ref['confirmed']==True and all(t['state']=='reached' and aligned(t['odom_xyyaw'],GOAL)
           and not(t['signed_m'] or t['turn_rad']) for t in traj[-2:]) and rec[-1]['at_final_goal'],'terminal')
    work={k:sum(r['action_work'][k] for r in rec) for k in ('maintenance','maintenance_fresh','fresh','requests')}
    work.update(decision=work['requests']-work['maintenance'],decision_fresh=work['fresh']-work['maintenance_fresh'])
    require(all(ref['search_work'][k]['total']==x for k,x in work.items()) and work['requests']==val['queries'],'total requests')
    forward=fsum(max(0,f['command'][0]) for f in frames); reverse=fsum(max(0,-f['command'][0]) for f in frames)
    turn=fsum(abs(f['command'][1]) for f in frames)
    require(abs(forward+reverse-sw['distance_m'])<1e-7 and abs(reverse-ref['reverse_m'])<1e-7 and
            abs(turn-sw['absolute_turn_rad'])<1e-7 and ref['wall_launch']==result['elapsed'],'distance')
    def final_use(k):return max((f['v'] for f in frames if f[k]),default=None)
    exits={}
    for k in ('body_m','centre_m','envelope_m'):
        first=next(f['v'] for f in frames if f[k]>3+1.e-9)
        require(all(f[k]>3+1.e-9 for f in frames[first-1:]) and measure(end)[k]>3,'outside continuity')
        exits[k]=first
    metrics=dict(reports=n,entities=n+1,paired_packets=2*n,end=end,elapsed_s=n/10,last_stamp_s=(n+1)/10,
                 wall_launch_s=result['elapsed'],distance_m=forward+reverse,reverse_m=reverse,forward_m=forward,
                 abs_turn_deg=degrees(turn),moves=Counter(f['mode'] for f in frames),work=work,exits=exits,
                 last_prior_v={k:final_use(k) for k in ('incoming_prior','outgoing_prior','outgoing_prior_gates',
                     'plan_prior','plan_prior_gates')},repair_attempts=sum(r['repair_attempts'] for r in rec),
                 plan_gate_checks=sum(f['plan_gates'] for f in frames),prior_plan_checks=sum(f['plan_prior_gates'] for f in frames),
                 map_ms=fsum(r['map_ms'] for r in rec),plan_ms=fsum(r['planner_ms'] for r in rec),
                 final_map_cells=frames[-1]['cells'],audit_missing_received_ns=h['audit_missing_but_received_ns'])
    print(key,metrics,flush=True)
    if focus is not None:
        from tunnel193_focus import check_focus
        check_focus(p,m,frames,all_sweeps,focus,rec[130],load,hashfile,write)
    return dict(source=str(p),consumer_source=str(cp),metrics=metrics,frames=frames)


def run():
    ref=load(NAV/'tunnel193_final.json');release=load(NAV/'final_release.json');admit=load(NAV/'tunnel193_admit.json')
    require(release['seal']==ref['seal']==PIN and set(release['arms'])==set(ref['arms'])==set(ARMS) and
            release['all_original_pids_absent']==20 and release['lock_released'] and release['GPU_use_released']
            and admit['case']==ref['case']=='tunnel193','final report')
    m=routines()
    data={k:read_arm(k,ref['arms'][k],release['arms'][k],m) for k in ARMS}
    pairs={}
    for a,b in combinations(ARMS,2):
        k=a+'__'+b; other=ref['pairs'][k]; j=other['common']
        f1=data[a]['frames'];f2=data[b]['frames']
        require(min(len(f1),len(f2))==j,k+' shared length')
        first={name:next((x['v'] for x,y in zip(f1,f2) if x[name]!=y[name]),None)
               for name in [*other['first'],'path']}
        through=min([first[x] or j+1 for x in ('odom','ht','pose','cloud')])-1
        require(all(first[x]==y for x,y in other['first'].items()) and through==other['inputs_same_through'],k+' fork')
        pairs[k]=dict(first=first,common=j,inputs_same_through=through)
    require(not any(pairs['baseline__repair']['first'].values()),'do not merge different routes')
    result=dict(case='tunnel193',seal=PIN,goal=GOAL,source_sha256=HASHES,arms=data,pairs=pairs,
                scope='One closed-loop simulation per planner. Packet bytes checked for HT, odom, Path and status. '
                      'Cloud hashes are logged, point data not reprocessed. Each final entity is odometry only. '
                      'Prior usage and geometric exit are distinct. Request counts include cache hits and maintenance.')
    write(OUT/'tunnel193_four.json',result)
    print(pairs,flush=True)


if __name__=='__main__':run()
