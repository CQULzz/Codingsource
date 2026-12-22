"""Independent offline receipt and packet checks. Gated on each arm's completed release."""
from collections import Counter,defaultdict
from hashlib import sha256
from itertools import groupby
from math import dist,cos,sin,hypot,fsum,degrees
from pathlib import Path
from zipfile import ZipFile
import sys,json
import numpy as np
from draw import WS,OUT,require
from door_run import aligned,digest
from indoor391_map import inventory,read_wire
from tunnel120_run import grid,distance,read_cdr
from tunnel193_run import classify,write
from sensor_run import command

ROOT=Path('/mnt/data/scout_research_20261219/sim77')
REF=WS/'evidence/sim/foreground_v4'
ARMS=dict(refresh='tare39_v31brefresh',same_lattice='tare39_v31bsame',
          first_translation='tare39_v31bfirst',pair_path_ticks='scout39_v31bpair')
PIN='975bd0d02daf369077364c6c8322f9cfcaa75bbc7472134c03f2640007dd0f33'
TICK=100_000_000
N=391


def brief(rows,flag):
    intervals=[]
    for yes,group in groupby(rows,key=flag):
        if not yes:continue
        seq=list(group)
        intervals.append(dict(start_version=seq[0]['v'],end_version=seq[-1]['v']+1,intervals=len(seq),
            duration_s=len(seq)/10,ongoing_at_cutoff=seq[-1]['v']==390))
    return dict(total_s=sum(s['intervals'] for s in intervals)/10,
                longest_s=max((s['duration_s'] for s in intervals),default=0),runs=intervals)


class Ledger:
    def __init__(self,mode):
        self.mode=mode;self.hashes={}
        ref=self.load(REF/f'indoor391_{mode}_verified.json')
        post=self.load(REF/f'indoor391_{mode}_after.json')
        pre=self.load(REF/f'indoor391_{mode}_before.json')
        self.p=p=ROOT/ARMS[mode];self.official=ref['report']
        require(ref['mode']==mode and ref['catalog_sha256']==pre['catalog_sha256']==PIN and
                ref['source_folder']==str(p)==pre['command']['folder']==self.official['root'] and
                post['summary']['closed_and_reaped'] and post['host']['released_after_probe'] and
                self.official['metrics']['complete'] and ref['compared_with_frozen_391_reader'],'released study only')
        for name,sha in post['summary']['hashes'].items():require(self.h(p/name)==sha,'final hash')
        rel=self.doc('released.json');result=self.doc('result.json');sw=self.doc('sweep.json')
        cap=self.doc('capture.json');seal=self.doc('feedback/seal.json');closed=self.doc('feedback/closed.json')
        self.term=term=self.doc('feedback/terminal.json');cfg=self.doc('build.json')
        require(self.h(p/'feedback/seal.json')==closed['seal_sha256'] and closed['locked'] and seal['complete']
            and seal['session']==closed['session']==term['session'] and result['terminal_verified'] and result['safety_ok']
            and result['reason']=='terminal_receipt_sealed' and not result['rc'] and
            term['locked'] and not term['motion_issued'] and term['published_steps']==term['frames']==N and
            term['intervals']==N-1 and closed['stamp_ns']==N*TICK==term['stamp_ns'] and
            rel['GPU_use_released'] and rel['owned_simulations_running']==0 and cap['complete'] and cap['ready']
            and cap['continuous_pairs']==N and self.h(p/'feedback/gazebo_mesh.f64')==sw['mesh_sha256']
            and sw['ok'] and sw['poses']==N and self.h(p/'feedback/trajectory.jsonl')==term['trajectory_sha256']
            ==seal['trajectory_sha256']==sw['trajectory_sha256'] and
            self.h(p/'feedback/published_feedback.jsonl')==term['published_feedback_sha256']==seal['feedback_sha256']
            and self.h(p/'feedback/terminal.json')==seal['terminal_sha256'] and cfg['frame_budget']==N
            and cfg['study_sha256']==pre['checked']['study_sha256'],'terminal closure and identity')
        self.seal=seal;self.sw=sw;self.rel=rel
        self.tab={**seal['files'],**seal['consumer']['files']}
        require(seal['consumer']['matched_receiver_packets']==2*N and
            all(self.h(p/k)==v for k,v in self.tab.items()),'archives')
        self.index,missing=inventory(p,cap,self.tab)
        self.cdr=self.doc('consumer_cdr.json')
        require(not any(missing.values()) and self.cdr['complete'] and self.cdr['continuous_pairs']==N and
                self.cdr['sha256']==self.tab['consumer_cdr.zip'],'no archive gap')
        self.tr=self.doc('feedback/trajectory.jsonl');self.fb=self.doc('feedback/published_feedback.jsonl')
        self.primary=defaultdict(dict)
        for r in self.doc('audit.jsonl'):
            topic=r['topic'];row=r.get('result',r)
            if topic in ('ht','navigation_status','path','odom','points'):
                require(row['stamp_ns'] not in self.primary[topic],'duplicate observation')
                self.primary[topic][row['stamp_ns']]=row
        require(len(self.tr)==N and all(len(self.primary[k])==N for k in ('ht','navigation_status','path','odom','points')),
            'audit observer')
        self.tare=mode!='pair_path_ticks'
        if self.tare:self.upstream()
    def h(self,p):
        key=str(p.relative_to(WS) if p.is_relative_to(WS) else p)
        if key not in self.hashes:self.hashes[key]=digest(p)
        return self.hashes[key]
    def load(self,p):
        self.h(p)
        with p.open('rb') as f:return [json.loads(s) for s in f] if p.suffix=='.jsonl' else json.load(f)
    def doc(self,k):return self.load(self.p/k)
    def upstream(self):
        p=self.p;d=p/'bridge/evidence/tare'/p.name
        native=self.doc('native_check.json')
        require(all(self.h(Path(k))==v for k,v in native['sha256'].items()) and
              self.h(d/'receipts.jsonl')==self.seal['journal_sha256'] and
              self.h(d/'native.jsonl')==self.official['controller']['original_receipts_sha256'],'adapter ledger')
        self.shutdown=out=self.load(d/'exit.json')
        require(out==self.rel['native_exit']==self.official['controller']['native_exit'] and out['all_reaped'],'native release')
        for k,code in out['codes'].items():
            self.h(d/(k+'.log'));log=(d/(k+'.log')).read_text()
            if code==-6:require('signal_handler' in log and 'RCLError' in log and 'context is not valid' in log,'shutdown error')
        self.dec=self.load(d/'decisions.jsonl')
        rows=self.load(d/'receipts.jsonl')
        self.join={r['stamp_ns']:r for r in rows if r['kind']=='join'}
        self.issued={r['stamp_ns']:r for r in rows if r['kind']=='issued'}
        self.orig=defaultdict(dict);self.groups=[]
        for q in self.load(d/'native.jsonl'):
            if not q['index']:continue
            require(q['event'] not in self.orig[q['index']],'duplicate native event')
            self.orig[q['index']][q['event']]=q
        require(len(self.dec)==len(self.join)==len(self.issued)==len(self.orig)==N,'native evidence count')
    def tare_frame(self,v,t,n,path,pair):
        ns=TICK*v;row=self.dec[v-1];native=self.orig[v];src=native['input'];j=self.join[ns];issue=self.issued[ns]
        q=row['tare'];hand=n['handoff'];z=t['odom_xyyaw']
        names={'input','terrain_map','terrain_map_ext'}
        if v%5==0:names.update(('way_point','exploration_finish','global_path','local_path','runtime','runtime_breakdown'))
        require(set(native)==names and src['stamp_ns']==ns and src['source_ns']==ns-TICK and
                all(abs(native[k]['stamp_ns']-src['source_ns'])<=1 for k in ('terrain_map','terrain_map_ext')) and
                aligned(z,[*src['end_xyzyaw'][:2],src['end_xyzyaw'][3]]) and
                src['cloud_sha256']==t['cloud_sha256']==row['cloud_sha256']==q['cloud_sha256']
                and row['navigation']==n and row['stamp_ns']==q['stamp_ns']==ns and row['index']==q['index']==v
                and row['cdr_sha256']==j['cdr_sha256'] and
                all(j['cdr_sha256'][k]==r['sha256'] for k,r in pair.items()) and q==n['tare']
                and issue['ok']==n['ok'] and issue['version']==v and issue['word']==n['word'] and
                len(row['path'])==len(path) and all(aligned(a,b) for a,b in zip(row['path'],path)),'bridge '+str(v))
        if v>1:
            last=j['consumed_readback']
            require(last['path_stamp_ns']==last['nav_ack_ns']==ns-TICK and last['source_version']==v-1 and
                    aligned(z,last['entity_xyyaw']),'prior feedback')
        if v%5==0:
            wp=native['way_point'];raw=wp['xyz'];x,y,a=q['goal'];expected=[raw[0]-.1725*cos(a),raw[1]-.1725*sin(a)]
            require(wp['frame']=='map' and j['received_ns']<wp['stamp_ns']<issue['received_ns'] and
                    dist(expected,[x,y])<1e-8 and q['sensor_xyz']==raw and q['source_frame']==v and
                    q['state']=='new' and q['valid_through']==v+4 and native['local_path']['xyz']
                    and native['global_path']['xyz'],'TARE group '+str(v))
            self.groups.append(dict(v=v,raw=raw,source_ns=src['source_ns'],scout_ns=ns,waypoint_wall_ns=wp['stamp_ns'],
                goal=q['goal'],prefix=n.get('planned_end'),finished=native['exploration_finish']['data'],
                dispatch_key=(hand['current_dispatch'] or {}).get('key'),rule=hand['rule'],
                jump_m=dist(raw[:2],self.groups[-1]['raw'][:2]) if self.groups else None))
        if self.mode=='refresh':
            require((v<=4 and not q['source_frame'] and not n['ok'] and n['status']=='waiting_goal') or
                    (v>=5 and q['source_frame']==5*(v//5) and n['ok'] and n['target']==q['goal']==self.groups[-1]['goal']
                    and n['intermediate'] and not n['at_final_goal'] and not q['reset']
                    and hand['rule']==('replace' if v%5==0 else 'normal')),'refresh decisions')
        extras={}
        if self.mode=='first_translation':
            extras=dict(queued=hand['pending_source'],applied=hand['applied_source'],
                        dispatch=hand['current_dispatch'],transferred=hand['transferred'])
        return dict(**extras,terrain_deltas_ns=[native[k]['stamp_ns']-src['source_ns'] for k in ('terrain_map','terrain_map_ext')],upstream=q['source_frame'],waypoint=q['sensor_xyz'],goal=q['goal'],tare_state=q['state'],
                    wait_wall_ms=q['waiting_ms'],handoff_rule=hand['rule'],permit_source=hand['permit_source'],
                    motion_source=hand['motion_source'])
    def readback(self):
        frames=[];pub=[];wp=0;active=None;o=650;seen=np.zeros((1301,1301),bool)
        report=self.official;obs=report['observations']
        with ZipFile(self.p/'wire.zip') as w,ZipFile(self.p/'rejection_cdr.zip') as z,ZipFile(self.p/'consumer_cdr.zip') as c:
            require(len(c.namelist())==2*N,'consumed archive')
            for v,t in enumerate(self.tr,1):
                ns=TICK*v;pose=t['odom_xyyaw'];b=self.tr[v] if v<N else self.term
                page=self.index[v];pair=self.cdr['frames'][str(ns)];decoded={}
                for name,events in page.items():
                    for file,entry in sorted(events,key=lambda q:q[1]['seq']):
                        packet=read_cdr(w if file=='wire.zip' else z,entry,ns)
                        if name in ('ht','odom'):
                            require(packet==read_cdr(c,pair['/scout/'+name],ns),'consumer bytes')
                        if name=='ht':
                            a,(x,y)=grid(packet,ns,pose)
                            require(max(abs(x),abs(y))<=o-120,'world extent')
                            region=np.s_[o+x-120:o+x+121,o+y-120:o+y+121]
                            seen[region]|=a['me']
                            ht=self.primary['ht'][ns]
                            require(all(int(a[k].sum())==ht[k] for k in ('me','ob','hard','fresh')),'observer HT')
                        else:
                            obj,text=read_wire(packet,name,ns)
                            if name=='execution_status':pub.append(obj)
                            else:decoded[name]=obj
                            if name=='navigation_status':status_text=text
                n=decoded['navigation_status'];od=decoded['odom'];path=[[x,y,a] for x,y,_,a in decoded['path']]
                require(t['stamp_ns']==ns==n['map_ns']==n['plan_ns']==n['stamp_ns']==b['nav_ack_ns']==b['source_plan_ns']
                    and n['version']==v==b['source_version'] and b['source_status']==n==self.primary['navigation_status'][ns]
                    and od['xyz']==self.primary['odom'][ns]['xyz'] and aligned(pose,[*od['xyz'][:2],od['yaw']])
                    and aligned(pose,n['measured_pose']) and t['points']==self.primary['points'][ns]['points']
                    and decoded['actions']=={k:n[k] for k in ('stamp_ns','plan_ns','version','ok','word')}
                    and n['ok']==bool(path) and len(path)==n['path_poses']==self.primary['path'][ns]['poses'] and
                    (not path or (aligned(path[0],pose) and aligned(path[-1],n['planned_end'] if self.tare else n['target']))) and
                    abs(fsum(dist(a[:2],b[:2]) for a,b in zip(path,path[1:]))-n['path_m'])<=5.1e-6,'issued v'+str(v))
                count=int(seen.sum())
                require(count==n['measured_cells']==obs['cell_counts'][v-1] and n['prior_cells']==17393 and
                    n['executed_support_cells']==n['executed_prior_cells']+n['executed_measured_cells'] and
                    not(n['executed_unsupported_cells'] or n['executed_hard_cells']),'coverage v'+str(v))
                f=dict(v=v,t_s=(v-1)/10,pose=pose,cells=count,measured_m2=count/625,nav=n['status'],ok=n['ok'],
                    prior_support=n['executed_prior_cells'],prior_gates=n['prior_gates'],word=n['word'],
                    prefix=n.get('planned_end'),prefix_source=n.get('prefix_source'),path_count=len(path),path_m=n['path_m'],
                    body_m=distance(pose,.465,.35),envelope_m=distance(pose,.485,.37),centre_m=hypot(*pose[:2]),
                    cloud_sha256=t['cloud_sha256'],ht_sha256=pair['/scout/ht']['sha256'],odom_sha256=pair['/scout/odom']['sha256'],
                    outgoing=None)
                if self.tare:f.update(self.tare_frame(v,t,n,path,pair))
                else:f.update(goal=n['target'],decision_id=n['decision_id'],selected_v=n['decision_version'],
                            successor=n['successor'],goal_type=n['goal_type'],verified_continuations=n['verified_continuations'])
                if v%5==0 or v==N:f['path']=path
                if v<N:
                    d,w0=b['signed_m'],b['turn_rad']
                    if path!=active or t['state']!='tracking':wp=int(len(path)>1)
                    active=path;wp,dd,ww=command(pose,path,wp)
                    require(dist([d,w0],[dd,ww])<1.e-7 and (n['ok'] or not(d or w0)) and
                         aligned(b['odom_xyyaw'],[pose[0]+d*cos(pose[2]),pose[1]+d*sin(pose[2]),pose[2]+w0]),
                         'authorized movement '+str(v))
                    f['outgoing']=dict(ds=d,da=w0,kind=classify(d,w0),readback_v=v+1,state=b['state'])
                else:require(status_text==self.term['source_status_raw'] and aligned(pose,self.term['entity_xyyaw']),'terminal')
                frames.append(f)
        require(pub==self.fb and len(pub)==report['wire']['published_feedback_count'] and
             report['initial_cloud']==frames[0]['cloud_sha256'] and report['initial_pose']==frames[0]['pose'] and
             report['initial_cdr']=={'/scout/'+k:frames[0][k+'_sha256'] for k in ('ht','odom')},'wire identity')
        for f,g in zip(frames,frames[1:]):f['outgoing']['new_cells']=g['cells']-f['cells']
        return self.finish(frames)
    def finish(self,frames):
        steps=frames[:-1];moves=[f['outgoing'] for f in steps];metrics=self.official['metrics'];ctrl=self.official['controller']
        sums=dict(distance_m=fsum(abs(q['ds']) for q in moves),reverse_m=fsum(max(0,-q['ds']) for q in moves),
            rotation_rad=fsum(abs(q['da']) for q in moves),initial_m2=steps[0]['measured_m2'],
            last_m2=frames[-1]['measured_m2'],integral_m2_s=sum(x['cells']+y['cells'] for x,y in zip(steps,frames[1:]))/12500)
        require(all(abs(z-metrics[k])<1.e-7 for k,z in sums.items()) and
            abs(sums['distance_m']-self.sw['distance_m'])<1.e-7,'controller distances and measured union')
        sums['moves']=Counter(x['kind'] for x in moves)
        for name,cond in [('no_translation',lambda f:not f['outgoing']['ds']),
                ('no_motion',lambda f:f['outgoing']['kind']=='stop'),('no_growth',lambda f:not f['outgoing']['new_cells'])]:
            s=brief(steps,cond)
            require(all(s[k]==metrics[name][k] for k in s),'duration '+name)
            sums[name]=s
        for field,key in (('centre_m','center'),('body_m','whole_body'),('envelope_m','planner_envelope')):
            v=next((f['v'] for f in frames if f[field]>3+1e-9),None)
            require(v==metrics['first_crossing'][key]['version'],'prior exit')
            sums['first_'+key+'_out']=v
        sums['last_prior_support']=max((f['v'] for f in frames if f['prior_support']),default=None)
        sums['last_prior_gates']=max((f['v'] for f in frames if f['prior_gates']),default=None)
        sums['first_translation']=next((f['v'] for f in steps if f['outgoing']['ds']),None)
        require(sums['first_translation']==ctrl['first_translation'],'first translation')
        sums['end_pose']=frames[-1]['pose'];sums['statuses']=Counter(f['nav'] for f in steps)
        result=dict(mode=self.mode,source=str(self.p),hashes=self.hashes,metrics=sums,frames=frames,
            paired=False,scope='Single closed and released arm. v391 confirms the terminal proposal without motion.')
        if self.tare:
            gp=self.groups
            require(len(gp)==78 and len({q['waypoint_wall_ns'] for q in gp})==78 and
                all(u['waypoint_wall_ns']<v['waypoint_wall_ns'] for u,v in zip(gp,gp[1:])),'waypoint order')
            sums.update(raw_jump_over_1cm=sum((q['jump_m'] or 0)>.01 for q in gp),
                first_jump_v=next((q['v'] for q in gp if (q['jump_m'] or 0)>.01),None),
                first_changed_key=next((q['v'] for q in gp if q['dispatch_key']!=gp[0]['dispatch_key']),None),
                end_to_last_goal_m=dist(frames[-1]['pose'][:2],gp[-1]['goal'][:2]),
                last_translation_readback=max((f['v']+1 for f in steps if f['outgoing']['ds']),default=None),
                prefixes=Counter(f['prefix_source'] for f in steps if f['ok']),
                approved=sum(f['ok'] for f in steps),arrivals=sum(q['state']=='reached' for q in moves))
            hand=self.official['dispatch_audit']
            require(Counter(f['handoff_rule'] for f in steps)==hand['checks']['rules'],'handoff rules')
            count=Counter('no_permit' if not f['ok'] else 'prior_motion' if f['motion_source']!=f['upstream']
                          else 'current_motion' for f in steps)
            if self.mode=='first_translation':
                queued=[f for f in steps if f['queued'] is not None];count['queue']=len(queued)
                episodes=[]
                for version,group in groupby(queued,key=lambda f:f['queued']):
                    items=list(group);first=items[0];last=items[-1];nxt=frames[last['v']]
                    dispatch=first['dispatch'];source=first['motion_source']
                    require(all(f['ok'] and f['handoff_rule']=='first_translation' and f['permit_source']==version and
                        f['motion_source']==source and f['transferred'] and f['dispatch']['source']==source and
                        f['v']<=dispatch['first_due'] for f in items) and
                        not any(f['outgoing']['ds'] for f in frames[dispatch['issued']-1:last['v']-1]) and
                        last['outgoing']['ds'] and nxt['handoff_rule']=='apply_latest' and nxt['applied']==version
                        and nxt['motion_source']==version,'queued translation')
                    episodes.append(dict(issued=dispatch['issued'],first_transfer=first['v'],last_transfer=last['v'],
                                 deadline=dispatch['first_due'],motion_source=source,first_actual_translation=last['v'],
                                 end='translated',next_rule=nxt['handoff_rule']))
                require(episodes==hand['commitment']['episodes'],'translation commitment')
                result['episodes']=episodes
            require(count==hand['attribution']['counts'],'prior vs current motion')
            sums['motion_attribution']=count
            sums['terrain_clock_offset_histogram_ns']=[Counter(f['terrain_deltas_ns'][j] for f in frames) for j in (0,1)]
            if self.mode=='same_lattice':
                retained=[f['v'] for f in steps if f['handoff_rule']=='same_lattice']
                require(retained==hand['checks']['retained_versions']==[10,15,20] and all(
                    f['permit_source']==f['upstream'] and f['motion_source']==5 and
                    f['prefix']==frames[4]['prefix'] for f in frames[9:24]),'live revalidation originating at v5')
                group_detail=[]
                for v in range(365,391,5):
                    a=frames[v-1];n=min(v+5,391)
                    batch=frames[v-1:n-1];fb=frames[n-1]
                    k=next(j for j,s in enumerate(a['word']) if s in 'FR')
                    require(a['handoff_rule']=='replace' and all(f['ok'] and f['motion_source']==v and
                        f['pose'][:2]==fb['pose'][:2] and not f['outgoing']['ds'] and
                        f['outgoing']['kind']==('right' if v%10==5 else 'left') for f in batch),
                        'only turn during issued group')
                    require(a['word'][k]==('R' if v%10==5 else 'F') and k==2 and
                        abs(degrees(a['path'][k][2])-(45 if v%10==5 else 90))<1e-8,'first planned translation')
                    group_detail.append(dict(v=v,until=n,ticks=n-v,first_planned_gear=a['word'][k],
                        start_deg=degrees(a['pose'][2]),before_translation_deg=degrees(a['path'][k][2]),
                        last_readback_deg=degrees(fb['pose'][2]),area_delta_m2=(fb['cells']-a['cells'])/625,
                        readback_translation_m=fsum(abs(f['outgoing']['ds']) for f in batch)))
                result['terminal_groups']=group_detail
            result.update(groups=gp,shutdown=self.shutdown)
        print(self.mode,{k:a for k,a in sums.items() if len(str(a))<220},flush=True)
        if not self.tare:self.scout_order(result)
        return result

    def scout_order(self,result):
        from tunnel120_run import canonical
        archive=self.p/'planning_order.jsonl'
        require(self.h(archive)==self.seal['journal_sha256'],'sealed Scout journal')
        entries=self.load(archive);chain=self.seal['chain'];prev='0'*64;joined=None;index=0;feedback=0
        frames=result['frames'];issued=[];arrivals=[]
        for seq,item in enumerate(entries,1):
            h=item.pop('sha256')
            require(item['seq']==seq and item['prev']==prev and canonical(item)==h,'Scout order digest')
            prev=h
            if item['kind']=='execution':
                require(joined is None and json.loads(item['raw'])==self.fb[feedback],'execution order')
                feedback+=1
            elif item['kind']=='join':
                require(joined is None and item['ns']==TICK*(index+1) and
                    item['hashes']=={k:frames[index][k+'_sha256'] for k in ('ht','odom')},'join identity')
                joined=item['ns']
            else:
                f=frames[index];v=index+1;status=self.primary['navigation_status'][joined]
                require(item['kind']=='issued' and joined==item['ns']==TICK*v and item['version']==v and
                    item['stable_sha256']==canonical({k:w for k,w in status.items() if k not in ('map_ms','planner_ms')})
                    and item['choice_sha256']==canonical(status.get('exploration_choice')) and
                    item['study']['policy']==self.mode and item['study']['ok']==status['ok'],'decision order')
                if item['fresh']:
                    require(f['selected_v']==v and f['decision_id']==len(issued)+1,'decision boundary')
                    issued.append(dict(v=v,goal=f['goal'],type=f['goal_type'],arrival_v=None))
                if v<N and f['outgoing']['state']=='reached':
                    require(aligned(frames[v]['pose'],issued[-1]['goal']) and not
                      (f['outgoing']['ds'] or f['outgoing']['da']),'stationary confirmation')
                    issued[-1]['arrival_v']=v+1;arrivals.append(v+1)
                index+=1;joined=None
        require(len(entries)==chain['events'] and index==chain['versions']==N and
            feedback==len(self.fb)==chain['feedback'] and prev==chain['final_chain_sha256'] and
            arrivals==self.official['metrics']['arrival_versions'] and
            [z['v'] for z in issued]==self.official['metrics']['new_dispatch_versions'],'decision chain')
        result.update(dispatches=issued,successors=[f['v'] for f in frames if f['successor'] is not None])
        result['metrics'].update(approved=sum(f['ok'] for f in frames[:-1]),arrivals=len(arrivals),
            last_translation_readback=max(f['v']+1 for f in frames[:-1] if f['outgoing']['ds']),
            final_goal_distance_m=dist(frames[-1]['pose'][:2],issued[-1]['goal'][:2]))


def run(mode):
    result=Ledger(mode).readback()
    write(OUT/f'indoor391_v31b_{mode}.json',result)


if __name__=='__main__':run(sys.argv[1])
