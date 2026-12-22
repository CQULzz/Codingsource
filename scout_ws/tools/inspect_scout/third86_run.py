"""Read-only CPU audit of the sealed 16_35_48 replay. No ROS, GPU, planner or control."""
from collections import Counter,defaultdict
from hashlib import sha256
from math import dist,fsum,atan2,degrees,isfinite
from pathlib import Path
import json,sys
import numpy as np
from scipy.spatial.transform import Rotation
from draw import WS,OUT,require
from indoor391_map import read_wire
from door_run import aligned,digest
from oct86_run import grid,expand
from tunnel193_run import load,write,HASHES,hashfile

ROOT=Path('/mnt/data/scout_research_20261219/third86.lvsbl3de')
PRO=WS/'evidence/perception/third86_v1'
GEOM=PRO.parent/'third_geometry_v1'
NAME='third86_replay'
N=756
S=.04
PIN='97937ce17fc16202a0cb3d9f649cff52c471afaad2d9096c7da3260846cc7826'
WINDOWS={'comparison':(76,108),'primary':(519,544),'all':(1,N)}
RAW=['actions','global_path','ht','navigation_status','odom','path']
FIELDS=('me','ph','v','hard','fresh','ob')


def check_source():
    seal=load(ROOT/'sealed.json');manifest=load(ROOT/'manifest.json');summary=load(ROOT/'summary.json')
    release=load(PRO/'released.json');integrity=load(PRO/'blind_integrity.json')
    require(hashfile(ROOT/'sealed.json')==PIN==integrity['archive_seal_sha256'] and
        all(hashfile(ROOT/k)==v for k,v in seal['sha256'].items()) and seal['frames']==manifest['frames']==N
        and release['released_frames']==N==summary['same_stamp_ack']==integrity['ack_count']
        and seal['raw_cdr']==integrity['raw_cdr']==N*6 and not release['control'] and release['lock_available']
        and not release['matched_live_processes'] and len(release['launched'])==3 and release['clean_exit']==release['launched']
        and not manifest['control'] and not summary['additional_plans'] and not summary['goal_inputs']
        and manifest['raw_topics']==RAW and manifest['profile']['sync_nav'] and not manifest['profile']['sim_prior']
        and manifest['profile']['goal']=='auto' and manifest['profile']['variance_profile']=='t119','archive and scope')
    for k,name in [('inputs.json','input_sha256'),('PREREGISTRATION.md','preregistration_sha256')]:
        require(hashfile(ROOT/'input'/k)==hashfile(PRO/'protocol'/k)==manifest[name]==integrity[name],'preregistration')
    pre=load(ROOT/'input/inputs.json')
    require(pre['raw_scans']==765 and pre['raw_enu']==1514 and pre['excluded_raw_1based']==list(range(1,10))
        and len(pre['paired'])==N and pre['paired'][518]['ns']==1788251802012328386
        and pre['paired'][543]['ns']==1788251804508729219,'frozen windows')
    for filename in ('motion.py','lattice.py'):
        source=PRO/'src/scout_navigation/scout_navigation'/filename
        installed=Path(manifest['installed_runtime']['scout_navigation']['root'])/filename
        require(hashfile(source)==hashfile(installed)==manifest['source_sha256'][str(source.relative_to(WS))]
              ==manifest['source_sha256'][str(installed.relative_to(WS))],'frozen geometry')
    sys.path.insert(0,str(PRO/'src/scout_navigation'))
    from scout_navigation import motion as m
    sys.path.pop(0)
    require(Path(m.__file__).resolve()==source.parent/'motion.py' and
            not any(k in sys.modules for k in ('rclpy','torch','cupy')),'read-only process')
    return seal,manifest,summary,pre,integrity,m


def fingerprint(a,ht,ns,od):
    h=sha256(np.asarray([ns],'<i8').tobytes()+np.asarray([*ht['center'][:2],S],'<f8').tobytes())
    for k in ('h',*FIELDS,'s'):
        h.update(k.encode())
        for key in ([k] if k!='s' else [f's{j}' for j in range(8)]):
            h.update(a[key][::-1,::-1].tobytes(order='C'))
    base=np.eye(4);base[:3,:3]=Rotation.from_quat(od['xyzw']).as_matrix();base[:3,3]=od['xyz']
    odsum=sha256(np.asarray([*base.ravel(),od['twist'][0]],'<f8').tobytes()).hexdigest()
    return dict(ht_fields=h.hexdigest(),odom_fields=odsum),base


def receipts(v,ns,src,idx,clock,receipt_hash,r):
    ack={}
    for k in ('producer','consumer','released'):
        packet=(ROOT/k/f'{v:04}.json').read_bytes();q=json.loads(packet)
        require(sha256(packet).hexdigest()==receipt_hash[k][v-1] and q['frame']==v and q['ns']==ns,'receipt hash')
        ack[k]=q
    pr=ack['producer'];co=ack['consumer'];ms=clock['ms']
    require(pr['status_sha256']==sha256(json.dumps(r,sort_keys=True,separators=(',',':')).encode()).hexdigest()==idx['status_sha256']
        and pr['input_sha256']==src['payload_sha256'] and pr['raw_index']==src['raw_index']==v+9
        and pr['bracket']==src['bracket'] and pr['source_cloud_arrival_ns']==src['arrival']
        and pr['source_input_ready_ns']==src['released']==max(src['arrival'],*src['odom_arrivals'])
        and pr['source_odom_arrivals']==src['odom_arrivals'] and co['consumed']==idx['consumed']
        and co['status']==r['status'] and co['word']==r['word'] and co['authorized']==r['ok']
        and pr['release_ns']<=pr['gpu_enter_ns']<=pr['gpu_return_ns']<=co['paired_ns']<=co['ingest_ns']
        <=co['ingested_ns']<=co['plan_start_ns']<=co['decision_ns']<=pr['ack_ns']<=idx['archived_ns']<=ack['released']['ready_ns']
        and abs((pr['ack_ns']-pr['release_ns'])/1e6-ms['release_to_ack'])<1e-6
        and abs((co['decision_ns']-pr['release_ns'])/1e6-ms['release_to_decision'])<1e-6,'source or ACK mismatch')
    return pr['release_ns'],ack['released']['ready_ns']


class History:
    def __init__(self):
        self.o=540;shape=(1081,1081)
        self.maps={k:np.zeros(shape,dtype=bool) for k in ['seen','hard','veto','direct','scored']}
        self.first=np.zeros(shape,np.uint16);self.last=np.zeros(shape,np.uint16)
    def update(self,v,a,centre,r):
        self.a=a;self.c=centre;self.v=v
        x,y=centre;o=self.o;require(max(abs(x),abs(y))<=o-120,'map bounds')
        sl=np.s_[o+x-120:o+x+121,o+y-120:o+y+121]
        w={k:z[sl] for k,z in self.maps.items()}
        self.local=w;self.start=self.first[sl];self.recent=self.last[sl]
        self.start[a['hard']&~w['hard']]=v;self.recent[a['hard']]=v
        w['hard']|=a['hard'];w['seen']|=a['me'];w['veto']&=~a['fresh'];w['veto']|=a['ob']|w['hard']
        w['direct'][:]=a['me']&~w['veto'];w['scored'][:]=np.isfinite(a['s0'])
        require(all(int(np.count_nonzero(self.maps[k]))==r['measured_cells' if k=='seen' else k]
                  for k in ('seen','direct','veto','scored')),'world counts '+str(v))
    def ij(self,cell):
        i,j=cell[0]-self.c[0]+120,cell[1]-self.c[1]+120
        require(0<=i<241 and 0<=j<241,'off-page cell')
        return i,j
    def reason(self,q):
        ij=self.ij(q);a=self.a;w=self.local
        if w['direct'][ij]:return None
        if w['hard'][ij]:return 'hard_now' if a['hard'][ij] else 'historical_hard'
        if w['veto'][ij]:return 'quality_now' if a['ob'][ij] else 'historical_quality'
        return 'lost_measurement' if w['seen'][ij] else 'never_measured'
    def footprint(self,cells):
        ij=tuple(np.array([self.ij(q) for q in cells]).T)
        raw={k:int(np.count_nonzero(self.a[k][ij])) for k in ('me','fresh','hard','ob','v')}
        raw.update(unknown=len(cells)-raw['me']-raw['ob'],quality=raw['ob']-raw['hard'],
                   scored=int(self.local['scored'][ij].sum()))
        missing=Counter(z for q in cells if (z:=self.reason(q)))
        return dict(cells=len(cells),raw=raw,direct=int(self.local['direct'][ij].sum()),missing=missing,sufficient=not missing)
    def gate(self,key,m):
        x,y,k,z=key;ij=self.ij(key);value=float(self.a['s'+str(k)][ij]);root=m.centre(key)
        return dict(cell=[x,y],direction=k,threshold=z,score=value if isfinite(value) else None,
            passed=isfinite(value) and value>=z/100,missing=self.reason((x,y)),centre_missing=self.reason(root),
            fresh=bool(self.a['fresh'][ij]))
    def assess(self,m,body,keys):
        support=body|{k[:2] for k in keys}|{m.centre(k) for k in keys}
        bad=[dict(cell=q,reason=reason) for q in sorted(support) if (reason:=self.reason(q))]
        checks=[self.gate(key,m) for key in sorted(keys)]
        return dict(sweep_cells=len(body),support_cells=len(support),lost=bad,missing=Counter(q['reason'] for q in bad),
          gates=len(keys),failed_gates=[q for q in checks if not q['passed']],checks=checks,
          admissible=not bad and all(q['passed'] for q in checks))
    def crop(self,box,k):
        l,r,b,t=box;i,j=self.ij((l,b));u,z=self.ij((r,t));sl=np.s_[i:u+1,j:z+1]
        a=self.a;w=self.local
        codes=np.select([a['hard'],a['ob'],w['scored'],a['me']],[4,3,2,1],default=0)
        def lines(mask):return [''.join(map(str,q)) for q in mask[sl].astype(np.uint8).T[::-1]]
        score=a[f's{k}'][sl].T[::-1]
        return dict(bounds=box,direction=k,current=lines(codes),history=lines(w['hard']&~a['hard']),
            fresh=lines(a['fresh']),veto=lines(w['veto']),score=[[float(v) if isfinite(v) else None for v in row] for row in score])


def check_geometry(f,r,history,m,ref,previous,old):
    v=f['v'];p=f['pose'];i,j=m.tile(*p[:2],(0.,0.));k=m.yawbin(p[2]);dx,dy=m.T.OFF[k]
    front=history.gate((i+dx,j+dy,k,50),m);g=ref['readers'][0]
    require(g['key']==[*front['cell'],k,50] and g['score']==front['score'] and g['missing']==front['missing']
            and g['centre_missing']==front['centre_missing'],'front witness')
    f['front']=front
    for name,body in [('stop',m.measured_sweep(None,p)),('incoming_measured_sweep',m.measured_sweep(previous,p))]:
        detail=history.footprint(body)
        require(detail==ref[name],f'v{v} {name}')
        f[name]=detail
        if v in (85,519) and name=='stop':f['stop_cells']=sorted(body)
    if v in (85,519,98,107):
        q=r['why'][1];ij=history.ij(q)
        f['trigger']=dict(cell=q,reason=history.reason(q),first_hard=int(history.start[ij]),last_hard=int(history.recent[ij]),
            me=bool(history.a['me'][ij]),fresh=bool(history.a['fresh'][ij]),score=history.gate((*q,k,50),m)['score'])
    if v in (85,519):f['crop']=history.crop((i-23,i+23,j-18,j+18),k)
    if v in (97,98):
        f['crop']=history.crop((-118,-41,-46,27),4)
        f['goal_cells']=sorted(m.measured_sweep(None,r['target']))
        f['goal_check']=history.footprint(f['goal_cells'])
    if old is not None:
        prior,body,keys=old
        prior['next_check']=history.assess(m,body,keys);old=None
    if r['ok']:
        body,keys,_=expand(m,r,f['path'])
        now=history.assess(m,body,keys)
        require(now['admissible'] and len(body)==r['swept_measured_cells'] and
            len(keys)==r['scored_gates'] and abs(min(s['score']-s['threshold']/100 for s in now['checks'])-r['gate_margin'])<1e-8,
            'current path geometry')
        f['check']=now;f['sweep']=sorted(body);old=(f,body,keys)
    return old


def window(frames,span,peer):
    a,b=span;rows=frames[a-1:b];p=rows[0]['xyz'];q=rows[-1]['xyz']
    chord=dist(p[:2],q[:2]);dz=q[2]-p[2];travel=fsum(dist(x['pose'][:2],y['pose'][:2]) for x,y in zip(rows,rows[1:]))
    stats=dict(range=span,frames=len(rows),chord_m=chord,dz_m=dz,angle_deg=degrees(atan2(dz,chord)),travel_m=travel,
          median_roll_deg=float(np.median([f['rpy'][0] for f in rows])),median_pitch_deg=float(np.median([f['rpy'][1] for f in rows])),
          full_scored=sum(f['stop']['cells']==f['stop']['raw']['scored'] for f in rows),
          full_measured=sum(f['stop']['cells']==f['stop']['raw']['me'] for f in rows),
          any_fresh=sum(bool(f['stop']['raw']['fresh']) for f in rows),
          any_current_hard=sum(bool(f['stop']['raw']['hard']) for f in rows),
          any_quality=sum(bool(f['stop']['raw']['quality']) for f in rows),
          any_old_hard=sum('historical_hard' in f['stop']['missing'] for f in rows),
          full_effective=sum(f['stop']['sufficient'] for f in rows),
          forward_pass=sum(f['front']['passed'] for f in rows),enter=sum(f['status']!='unsafe_ingress' for f in rows),
          status=Counter(f['status'] for f in rows),permitted=[f['v'] for f in rows if f['ok']])
    require(stats['status']==peer['status'] and stats['enter']==peer['enter'] and stats['permitted']==peer['permitted']
       and stats['forward_pass']==peer['front_current']['pass'] and stats['full_effective']==peer['stop']['full']
       and abs(stats['angle_deg']-peer['pose']['chord_angle_deg'])<1e-8 and abs(travel-peer['pose']['travel_m'])<1e-8,'window')
    return stats


def run():
    seal,man,summary,inp,integrity,m=check_source()
    index=load(ROOT/'frames.jsonl');timing=load(ROOT/'timings.jsonl');rh=load(ROOT/'receipts.json')
    primary=defaultdict(dict);seen_topics=defaultdict(list);frames=[];history=History();previous=None;old=None
    peer=load(GEOM/'audit.json');records=load(GEOM/'records.jsonl')
    require(hashfile(GEOM/'records.jsonl')==peer['records_sha256'] and hashfile(GEOM/'audit.py')==peer['audit_sha256'],
            'geometry references')
    for q in load(ROOT/'replay.jsonl'):
        k=q['topic'];require(k not in ('goal_pose','execution_status') and 'error' not in q,'unexpected interface')
        if k not in man['primary_topics']:continue
        val=q.get('result',q);ns=val['stamp_ns'];require(k not in primary[ns],'duplicate primary')
        primary[ns][k]=val;seen_topics[k].append(ns)
    require(all(seen_topics[k]==[x['ns'] for x in index] for k in man['primary_topics']) and
            all(len(z)==N for z in rh.values()) and len(primary)==N,'primary sequences')
    points=sha256();last=0;lock=None;raw_count=0
    for v,(idx,src,clock,ref) in enumerate(zip(index,inp['paired'],timing,records,strict=True),1):
        ns=idx['ns'];q=primary[ns];folder=ROOT/'frames'/f'{v:04}';blobs={}
        require(v==idx['frame']==src['index']==clock['frame']==ref['frame'] and ns==src['ns']==clock['ns']==ref['ns']
                and src['bracket'][0]<=ns<=src['bracket'][1] and src['bracket'][1]-src['bracket'][0]==100000000
                and sorted(q)==idx['primary_topics']==sorted(man['primary_topics']) and sorted(idx['sha256'])==RAW
                and sorted(k.stem for k in folder.glob('*.cdr'))==RAW,'frame '+str(v))
        for k,h in idx['sha256'].items():
            blobs[k]=(folder/(k+'.cdr')).read_bytes();raw_count+=1
            require(sha256(blobs[k]).hexdigest()==h,'raw CDR '+k)
        points.update(bytes.fromhex(src['payload_sha256']))
        a,c=grid(blobs['ht'],ns,q['ht']);od=read_wire(blobs['odom'],'odom',ns)[0]
        pose=[*od['xyz'][:2],od['yaw']];finger,base=fingerprint(a,q['ht'],ns,od)
        require(finger==idx['consumed'] and np.allclose(base,src['base'],rtol=0,atol=1e-9) and
                max(abs(c[j]*S-pose[j]) for j in (0,1))<.020001,'decoded sensor inputs '+str(v))
        r=read_wire(blobs['navigation_status'],'navigation_status',ns)[0]
        action=read_wire(blobs['actions'],'actions',ns)[0]
        local,glob=[read_wire(blobs[name],'path',ns)[0] for name in ('path','global_path')]
        path,global_path=[[[x,y,h] for x,y,_,h in points3] for points3 in (local,glob)]
        ok=r['ok'];tag='v'+str(v)
        if ok and lock is None:lock=r['target'];first=v
        require(r==q['navigation_status'] and v==r['version'] and ns==r['plan_ns']==r['map_ns']==r['stamp_ns']
                and aligned(pose,r['measured_pose']) and aligned(pose,ref['pose']) and action=={k:r[k] for k in
                ('stamp_ns','plan_ns','version','ok','word')} and r['target']==lock and r['auto_locked']==(lock is not None)
                and not any(r[k] for k in ('prior_cells','prior_checks','prior_gates','swept_prior_cells','swept_hard_cells',
                'swept_unsupported_cells')) and r['execution']=='idle' and ok==bool(path)==bool(glob)==bool(r['word'])
                and r['status']==idx['state']==ref['status'] and r['why']==ref['why'] and r['changes']==ref['changes']
                and len(path)==r['path_poses']==q['path']['poses'] and len(glob)==q['global_path']['poses'] and
                abs(fsum(dist(x[:2],y[:2]) for x,y in zip(path,path[1:]))-r['path_m'])<5.1e-6,tag+' output')
        if ok:
            require(aligned(path[0],pose) and aligned(path[-1],lock) and aligned(global_path[0],path[len(r['ingress'])])
                  and aligned(global_path[-1],lock) and all(any(aligned(y,x) for x in path) for y in global_path),
                  tag+' original waypoints')
        begin,last_ready=receipts(v,ns,src,idx,clock,rh,r);require(last<=begin,tag+' release order');last=last_ready
        history.update(v,a,c,r)
        f=dict(v=v,raw_scan=v+9,ns=ns,seconds=(ns-man['first_ns'])/1e9,pose=pose,xyz=od['xyz'],grid_center=c,
            rpy=Rotation.from_matrix(np.asarray(src['base'])[:3,:3]).as_euler('xyz',degrees=True).tolist(),
            status=r['status'],why=r['why'],changes=r['changes'],ok=ok,target=lock,word=r['word'],path_m=r['path_m'],
            path=path,global_path=global_path,measured_cells=r['measured_cells'],ack_ms=clock['ms']['release_to_ack'])
        if ok:f.update(local_xyzh=local,global_xyzh=glob)
        old=check_geometry(f,r,history,m,ref,previous,old);previous=pose
        frames.append(f)
    windows={k:window(frames,span,peer['windows'][k]) for k,span in WINDOWS.items()}
    require(not old and raw_count==N*6 and points.hexdigest()==integrity['original_points_aggregate_sha256']
        and windows['all']['status']==summary['states']==seal['states'] and first==seal['lock_version']
        and lock==seal['locked_goal'] and windows['all']['permitted']==[97,104,105,106],'final ledger')
    for f in frames:
        if not f['ok']:continue
        x=f['next_check'];y=records[f['v']-1]['next_source']['old_geometry']
        require(all(x[k]==y[k] for k in ('gates','sweep_cells','support_cells','missing','admissible'))
             and [{k:v for k,v in z.items() if k in ('cell','direction','threshold','score')} for z in x['failed_gates']]
             ==[{k:v for k,v in z.items() if k!='last_crop'} for z in y['failed_gates']],'next source geometry')
    stats=np.percentile([f['ack_ms'] for f in frames],[0,50,95,100]).tolist()
    require(np.allclose(stats,seal['timing_ms_min_median_p95_max']['release_to_ack']),'receipt statistics')
    out=dict(source=str(ROOT),source_sha256=HASHES,seal=PIN,bag=inp['name'],origin=inp['origin'],goal=lock,lock_v=first,
        raw_cdr=raw_count,raw_clouds=inp['raw_scans'],excluded=inp['excluded_raw_1based'],windows=windows,
        duration_s=frames[-1]['seconds'],release_to_ack_ms_min_median_p95_max=stats,frames=frames,
        codes=['unknown','measured without readable score','measured with all eight scores','current quality veto','current hard'],
        scope='Fixed sensor replay, no prior or command execution. Raw HT, odometry, local/global Path, action and status CDR '
              'independently decoded. Input cloud payloads and ENU brackets checked by receipt and sealed ledger, not decoded '
              'again here. History computed strictly in sequence. Offsets on displayed HT crops are world cells at 4 cm. '
              'Historical hard flags and present scores can coexist. Front samples are diagnostics, not admission decisions. '
              'The one-frame reassessment of an old Path uses its original start, not a replan from a new pose. '
              'ENU pose differences are not a survey of terrain, steps or safety.')
    write(OUT/(NAME+'.json'),out)
    print(windows,flush=True)
    for f in frames:
        if f.get('trigger') or f['ok']:print(f['v'],f.get('trigger'),f.get('next_check',{}).get('lost'),flush=True)
    return out


if __name__=='__main__':run()
