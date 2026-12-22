"""Independent read-only audit of the second real bag and its two replays.

From scout_ws: python3 -B tools/inspect_scout/real667_run.py
Only the Python standard library. No ROS, navigation, simulation or GPU imports.
audit() does not write. The CLI writes only evidence/visual/real667_run.json.
"""
from bisect import bisect_left
from collections import Counter, defaultdict
import gzip
from hashlib import sha256
import json
from math import acos, atan2, dist, hypot, remainder, sin, tau
from pathlib import Path
import re
import sqlite3
from statistics import median
from struct import unpack_from
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[2]/'evidence'
FULL = ROOT/'perception/real_second_full.vX2DyW3E'
SHORT = ROOT/'perception/real_second.ornxDSXJ'
OUT = ROOT/'visual/real667_run.json'
SEALED = {FULL:'a7995664c05b395acc79744b8df0fa7f688a3bbe467fae62d890aa2a30d97f72',
          SHORT:'6bfcba7f64246b5d6b0a49b02b5c5dcdd88ba0f6fbd72b416d74fc9985529ea7'}
TOPICS = ('odom','points','elevation','ht','path','global_path','navigation_status','untraversed')
RAW = ('/tf_static','/fixposition/odometry_enu','/rslidar_points')
LAYERS = ['h','ph','me','v','ob','hard','fresh']+['s'+str(i) for i in range(8)]


def check(ok,msg):
    if not ok:
        raise ValueError(msg)


def read(path):
    return json.loads(path.read_bytes())


def digest(path):
    h = sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):
            h.update(block)
    return h.hexdigest()


class Reader:
    """Little-endian ROS 2 CDR. Alignment is relative to the four-byte encapsulation."""
    def __init__(self,data):
        check(data[:2]==b'\x00\x01','unexpected CDR encapsulation')
        self.b = memoryview(data)[4:]
        self.i = 0

    def take(self,n,align=1):
        pos = (self.i+align-1)//align*align
        self.i = pos+n
        check(self.i<=len(self.b),'truncated CDR')
        return self.b[pos:self.i]

    def u32(self):
        return unpack_from('<I',self.take(4,4))[0]

    def string(self):
        v = self.take(self.u32())
        check(v[-1]==0,'unterminated CDR string')
        return bytes(v[:-1]).decode()

    def header(self):
        sec,nsec = self.u32(),self.u32()
        check(nsec<10**9,'bad stamp')
        return sec*10**9+nsec,self.string()

    def pose(self):
        v = unpack_from('<7d',self.take(56,8))
        return v[:3],v[3:]

    def cloud(self):
        ns,frame = self.header()
        height,width = self.u32(),self.u32()
        fields = [(self.string(),self.u32(),self.take(1)[0],self.u32()) for _ in range(self.u32())]
        big,point_step,row_step = self.take(1)[0],self.u32(),self.u32()
        payload = self.take(self.u32())
        check(frame=='rslidar' and not big and row_step==width*point_step and len(payload)==height*row_step
              and fields[:3]==[(k,i*4,7,1) for i,k in enumerate('xyz')],'raw PointCloud2 layout')
        return ns,sha256(payload).hexdigest(),height*width


def unit(q):
    norm = hypot(*q)
    return tuple(v/norm for v in q)


def interpolate(a,b,f):
    """Shortest-arc quaternion interpolation, independent of the replay implementation."""
    a,b = unit(a),unit(b)
    dot = sum(x*y for x,y in zip(a,b))
    if dot<0:
        b,dot = [-v for v in b],-dot
    angle = acos(min(1.,dot))
    s,t = (1-f,f) if angle<1e-8 else (sin((1-f)*angle),sin(f*angle))
    return unit([s*x+t*y for x,y in zip(a,b)])


def matrix(q):
    x,y,z,w = unit(q)
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]


def raw_bag(pre):
    """Read only the three source streams. No navigation or derived topics from the bag."""
    folder = Path(pre['selected'])
    info, = [v for v in pre['candidates'] if v['folder']==str(folder) and v['usable']]
    file, = folder.glob('*.db3')
    check(digest(folder/'metadata.yaml')==info['metadata_sha256'] and file.stat().st_size==info['db_bytes']
          and pre['source_fields']==list(RAW),'recording identity')
    db = sqlite3.connect(file.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    poses,clouds,calibration,counts = {},[],{},Counter()
    chain = list(zip(info['static_chain'],info['static_chain'][1:]))
    try:
        db.execute('PRAGMA query_only=ON')
        ids = {i:name for i,name,fmt in db.execute('SELECT id,name,serialization_format FROM topics')
               if name in RAW and fmt=='cdr'}
        check(len(ids)==3 and set(ids.values())==set(RAW),'raw recording topics')
        sql = 'SELECT id,topic_id,data FROM messages WHERE topic_id IN (?,?,?) ORDER BY timestamp,id'
        for rid,k,data in db.execute(sql,tuple(ids)):
            name = ids[k]
            counts[name] += 1
            r = Reader(data)
            if name==RAW[0]:
                for _ in range(r.u32()):
                    _,parent = r.header()
                    key = parent,r.string()
                    tr,q = r.pose()
                    if key in chain:
                        m = [row+[v] for row,v in zip(matrix(q),tr)]+[[0.,0.,0.,1.]]
                        check(m==info['matrices'][chain.index(key)],'static transform changed')
                        calibration[key] = tr
            elif name==RAW[1]:
                stamp,frame = r.header()
                check(frame=='FP_ENU0' and r.string()=='FP_POI','ENU coordinate frame')
                if not poses or stamp>next(reversed(poses)):
                    poses[stamp] = (*r.pose(),rid,sha256(data).hexdigest())
            else:
                stamp,h,n = r.cloud()
                clouds.append((stamp,h,n,rid,len(calibration)==len(chain)))
    finally:
        db.close()
    stamps = list(poses)
    check(counts==info['raw_topic_counts'] and len(stamps)==info['unique_odometry_stamps']
          and clouds[0][0]==info['first_raw_stamp_ns'] and set(calibration)==set(chain)
          and all(a[0]<b[0] for a,b in zip(clouds,clouds[1:])),'source sequence')
    origin,raw,skipped = None,[],[]
    for idx,(ns,h,n,rid,ready) in enumerate(clouds,1):
        j = max(1,bisect_left(stamps,ns))
        if ns<stamps[0] or j==len(stamps) or stamps[j]-stamps[j-1]>250000000 or not ready:
            skipped.append(dict(raw_scan_index=idx,stamp_ns=ns,source_sha256=h,
                                reason='outside_enu_range' if not stamps[0]<=ns<=stamps[-1] else
                                       'static_chain_incomplete' if not ready else 'bracket_too_wide'))
            continue
        lo,hi = stamps[j-1:j+1]
        p,q,id0,h0 = poses[lo]
        u,v,id1,h1 = poses[hi]
        f = (ns-lo)/(hi-lo)
        rot = matrix(interpolate(q,v,f))
        point = [(1-f)*x+f*y+sum(a*b for a,b in zip(row,calibration[chain[0]]))
                 for x,y,row in zip(p,u,rot)]
        if origin is None:
            origin = point
        pose = [row+[x-o] for row,x,o in zip(rot,point,origin)]+[[0.,0.,0.,1.]]
        raw.append(dict(raw_scan_index=idx,raw_message_id=rid,raw_points=n,source_sha256=h,stamp_ns=ns,
                        bracket_ns=[lo,hi],odom_message_ids=[id0,id1],odom_cdr_sha256=[h0,h1],pose=pose))
    check(len(raw)==info['clouds_bracketed_by_stamp']==667 and raw[0]['raw_scan_index']==info['first_valid_index_1based']
          and raw[0]['source_sha256']==info['first_payload_sha256'] and raw[0]['bracket_ns']==info['first_bracket_ns']
          and raw[0]['stamp_ns']==info['first_valid_stamp_ns'],'raw bracketing')
    return raw,dict(bag=str(folder),metadata_sha256=info['metadata_sha256'],db_bytes=file.stat().st_size,
                    db_file=file.name,source_counts=dict(counts),unique_enu_stamps=len(stamps),
                    source_index_range=[raw[0]['raw_scan_index'],raw[-1]['raw_scan_index']],skipped=skipped,
                    static_chain=info['static_chain'],enu_origin_m=origin,
                    max_bracket_ns=max(q['bracket_ns'][1]-q['bracket_ns'][0] for q in raw))


def archive(folder,n):
    done = read(folder/'completed.json')
    check(digest(folder/'completed.json')==SEALED[folder] and done['run']==folder.name and not done['source_drift'],
          'completion record changed')
    hashes = {k:digest(folder/k) for k in done['raw_transcript_sha256']}
    check(hashes==done['raw_transcript_sha256'],'transcript hash mismatch')
    for name in ('completed.json','independent.json','summary.json','timeline.json' if n==667 else 'dual_audit.json'):
        hashes[name] = digest(folder/name)
    replay = list(map(json.loads,(folder/'replay.jsonl').open()))
    counts = Counter(e['topic'] for e in replay)
    head,*capture = map(json.loads,(folder/'capture.jsonl').open())
    summary = read(folder/'summary.json')
    independent = read(folder/'independent.json')
    check(head['ready'] and head.get('frames',head.get('count'))==len(capture)==n==done['gpu_frames']
          ==done['independent_frames']==done['same_stamp_acks']==summary['frames']==summary['same_stamp_ack']
          ==independent['frames'] and counts==done['primary_counts'] and summary['additional_plans']==0
          and not summary['goal_inputs'] and not counts['goal_pose'] and not counts['execution_status'],
          'recording completeness or unexpected control')
    series = {k:{} for k in (*TOPICS,'goal')}
    for e in replay:
        key,row = e['topic'],e.get('result',e)
        if key not in series:
            continue
        ns = row['stamp_ns']
        check(ns not in series[key] and (key=='navigation_status' or row['frame']=='map'),'topic or stamp')
        series[key][ns] = row
    stamps = [r['ns'] for r in capture]
    check(all(list(series[k])==stamps for k in TOPICS) and all(x<y for x,y in zip(stamps,stamps[1:])),
          'stamp sequence or missing topics')
    log = (folder/'replay.log').read_text()
    records = [json.loads(line.split('[scout_perception]: ',1)[1]) for line in log.splitlines()
               if '[scout_perception]: {' in line]
    model, = [e for e in records if 'weight_sha256' in e]
    bag, = [e for e in records if 'bag' in e]
    pub = [e for e in records if 'process_publish_ms' in e]
    ack = [e for e in records if 'ack_ns' in e]
    started = re.findall(r'^\[INFO\] \[([^]]+)\]: process started with pid \[(\d+)\]',log,re.M)
    closed = re.findall(r'^\[INFO\] \[([^]]+)\]: process has finished cleanly \[pid (\d+)\]',log,re.M)
    check(len(started)==3 and sorted(started)==sorted(closed) and all(log.count(s)==1 for s in done['exits'])
          and f'Replay completed {n} GPU frames. Hold=False' in log and 'sim_prior=False' in log
          and len(pub)==len(ack)==n and bag['first_ns']==stamps[0], 'replay process records')
    nav = list(series['navigation_status'].values())
    check(Counter(v['status'] for v in nav)==summary['states']==done['plan_states']==independent['states']
          and list(series['goal'])==[v['stamp_ns'] for v in nav if v['auto_locked']], 'states or goal window')
    for i,(c,p,a,v) in enumerate(zip(capture,pub,ack,nav,strict=True),1):
        ns = c['ns']
        ht = series['ht'][ns]
        check(v['version']==p['frame']==a['frame']==c['frame']==i and p['source']=='bag'
              and ns==v['stamp_ns']==v['map_ns']==v['plan_ns']==p['ns']==a['ack_ns']
              and v['search_profile']=='baseline' and v['execution']=='idle'
              and v['prior_cells']==v['prior_checks']==v['prior_gates']==0
              and series['points'][ns]['points']==p['points'] and ht['layers']==LAYERS and ht['resolution']==.04
              and ht['me']==ht['ph']==c['measured']==p['measured']
              and ht['all_eight_valid']==c['scored']==p['scored']
              and ht['fresh']==p['fresh'] and ht['hard']==p['hard'] and ht['ob']==p['obstacles']
              and ht['direction_varies']==p['varying'], f'{folder.name} v{i} timing or HT summary')
    files = read(folder/'sources.json')
    check(len(files)==done['source_count'],'source manifest size')
    return dict(series=series,capture=capture,independent=independent,hashes=hashes,summary=summary,
                files=files,model=model,bag=bag,pub=pub,ack=ack,counts=dict(counts),pids=dict(started))


def windows(frames,pred):
    groups = []
    for q in frames:
        if not pred(q):
            continue
        i = q['frame']
        if groups and i==groups[-1][1]+1:
            groups[-1][1] = i
        else:
            groups.append([i,i])
    return dict(frames=sum(b-a+1 for a,b in groups),ranges=groups,
                sensor_s=[[frames[a-1]['t_s'],frames[b-1]['t_s']] for a,b in groups])


def full_frames(run,raw,source):
    ref = run['independent']
    check(run['bag']['bag']==source['bag']==ref['bag'] and run['model']==ref['device']
          and dist(run['bag']['enu_origin_m'],source['enu_origin_m'])<1e-9
          and run['counts']==ref['primary_topic_counts'],'full source identity')
    rows,transitions,snapshots = [],[],{}
    prior_state = None
    path_xy = path_xyz = max_matrix = 0.
    for i,(c,r,p,a) in enumerate(zip(run['capture'],raw,run['pub'],run['ack'],strict=True),1):
        ns = c['ns']
        od,points,elev,ht,path,glob,v,untr = (run['series'][k][ns] for k in TOPICS)
        label = f'v{i}'
        expected = r.pop('pose')
        base = c['base']
        error = max(abs(x-y) for u,w in zip(base,expected,strict=True) for x,y in zip(u,w,strict=True))
        max_matrix = max(max_matrix,error)
        xyz = [u[3] for u in base[:3]]
        roll = atan2(base[2][1],base[2][2])
        pitch = atan2(-base[2][0],hypot(base[0][0],base[1][0]))
        yaw = atan2(base[1][0],base[0][0])
        check(ns==r['stamp_ns'] and r['source_sha256']==ref['source_sha256'][str(i)] and error<1e-9
              and dist(od['xyz'],xyz)<1e-9 and abs(remainder(yaw-od['yaw'],tau))<1e-9
              and dist(v['measured_pose'][:3],[*xyz[:2],yaw])<1e-9
              and max(abs(x-y) for x,y in zip(xyz[:2],ht['center'][:2]))<=.020001,label+' pose or source')
        check(v['status']==c['state'] and v['why']==c['why'] and v['auto_locked']==c['locked']
              and c['ingress']==bool(v['ingress'])==(v['status']!='unsafe_ingress')
              and sum(c['failure_categories'].values())==c['missing']<=c['body']
              and (not c['ingress'] or not c['missing']) and v['target']==v.get('requested_goal')==c['target']
              and (not c['locked'] or c['target']==ref['goal']),label+' navigation receipt')
        check(v['ok']==c['ok']==bool(path['poses'])==bool(glob['poses']) and v['path_poses']==c['poses']==path['poses']
              and v['path_m']==c['path_m'] and abs(path.get('length_xy_m',0.)-v['path_m'])<=5.1e-6
              and (v['ok'] or not v['word']) and v['untraversed_cells']==untr['marked_cells']<=v['measured_cells']
              and abs(v['measured_cells']*.0016-v['measured_m2'])<1e-7
              and abs(v['untraversed_cells']*.0016-v['untraversed_m2'])<1e-7
              and (not rows or v['measured_cells']>=rows[-1]['measured_cells']),label+' path or coverage')
        if c['locked']:
            goal = run['series']['goal'][ns]
            check(dist([*goal['xyz'][:2],goal['yaw']],c['target'])<1e-8
                  and abs(dist(xyz[:2],c['target'][:2])-v['remaining_goal_m'])<1e-8,label+' locked goal')
        if c['ok']:
            check(dist(path['start'],xyz)<1e-8 and dist([*path['end'][:2],path['end_yaw']],c['target'])<1e-8
                  and v['directional_gates']==v['scored_gates'] and v['swept_measured_cells']==v['swept_support_cells']
                  and v['swept_unsupported_cells']==v['swept_hard_cells']==0,label+' valid path')
        if rows:
            prev = rows[-1]
            path_xy += dist(xyz[:2],[prev['x'],prev['y']])
            path_xyz += dist(xyz,[prev[k] for k in ('x','y','z')])
        key = c['state'],c['locked'],c['ingress']
        if key!=prior_state:
            transitions.append(dict(frame=i,ns=ns,state=key[0],locked=key[1],ingress=key[2]))
            prior_state = key
        if c['snapshot']:
            file = FULL/f'grid_{i:04d}.cdr.gz'
            check(sha256(gzip.decompress(file.read_bytes())).hexdigest()==c['sha256'],label+' grid CDR')
            run['hashes'][file.name] = digest(file)
            for mark in c['snapshot']:
                check(mark not in snapshots,'duplicate landmark')
                snapshots[mark] = i
        rows.append(dict(frame=i,**r,stamp_ns_text=str(ns),t_s=(ns-raw[0]['stamp_ns'])/1e9,
                         dt_ns=ns-rows[-1]['stamp_ns'] if rows else None,
                         x=xyz[0],y=xyz[1],z=xyz[2],roll=roll,pitch=pitch,yaw=yaw,base=base,
                         xy_path_m=path_xy,xyz_path_m=path_xyz,pose_max_abs_error=error,
                         points=points['points'],elevation_points=elev['points'],grid_sha256=c['sha256'],
                         **{k:c[k] for k in ('measured','scored','body','missing','failure_categories','ingress',
                                            'locked','target','snapshot')},
                         **{k:v[k] for k in ('status','why','ok','path_poses','path_m','word','measured_cells',
                                            'measured_m2','untraversed_cells','untraversed_m2','sites','good_arcs',
                                            'scored_gates','gate_margin','changes')},
                         body_complete=not c['missing'],supported=c['body']-c['missing'],ingress_word=v['ingress'],
                         remaining_goal_m=v.get('remaining_goal_m'),global_path_poses=glob['poses'],
                         process_to_ack_ms=a['process_to_ack_ms'],pipeline_ms=p['pipeline_ms']))
    check(snapshots==ref['snapshots'] and transitions==ref['transitions'],'landmarks or state transitions')
    source.update(max_abs_base_matrix_error=max_matrix,verified_raw_payloads=len(rows),verified_poses=len(rows))
    return rows,transitions,snapshots


def npy(archive,key,fmt):
    """Read only scalar ns and small pose fields from the sealed 64-frame NPZs."""
    data = archive.read(key+'.npy')
    check(data[:8]==b'\x93NUMPY\x01\x00','unexpected NPZ header')
    return unpack_from('<'+fmt,data,10+unpack_from('<H',data,8)[0])


def compare64(full,short,rows):
    dual = read(SHORT/'dual_audit.json')
    ref = short['independent']
    check(short['bag']==full['bag'] and short['model']==full['model']==dual['device']
          and short['hashes']['preflight.json']==full['hashes']['preflight.json']
          and ref['source']==dual['source']==short['bag']['bag'] and not dual['missing_primary_ht_frames'],
          'prefix recording identity')
    differences = defaultdict(list)
    timing = Counter()
    attribution = []
    classifier_sha256 = {}
    for run,name in ((full,'stream_second.py'),(short,'check_second_recording.py')):
        key = 'src/scout_perception/test/'+name
        classifier_sha256[name] = digest(ROOT.parent/key)
        check(classifier_sha256[name]==run['files'][key], 'classification routine changed '+key)
    max_pose_diff = 0.
    for i,(r,c,q,d) in enumerate(zip(rows[:64],short['capture'],ref['rows'],dual['rows'],strict=True),1):
        ns = c['ns']
        check(i==c['frame']==q['frame']==d['frame'] and ns==q['ns']==d['ns']
              and c['grid_sha256']==d['independent_ht_sha256'] and d['main_ht'], 'prefix validation '+str(i))
        file = SHORT/'registered'/f'frame_{i:04d}.npz'
        h = digest(file)
        check(c['npz_sha256']==h,'NPZ hash '+str(i))
        short['hashes']['registered/'+file.name] = h
        with ZipFile(file) as z:
            stamp, = npy(z,'ns','q')
            root,base = npy(z,'root_m','3d'),npy(z,'base','16d')
        check(stamp==ns and dist(root,q['root_m'])<1e-9,'prefix NPZ pose')
        error = max(abs(x-y) for x,y in zip(base,[u for row in r['base'] for u in row],strict=True))
        max_pose_diff = max(error,max_pose_diff)
        old,new = q['missing_by_source'],r['failure_categories']
        delta = old.get('hard',0)-new.get('historical_hard',0)
        check(d['body_hard_current']==0 and old.get('hard',0)==d['body_hard_latched_only']
              and old.get('never',0)==new.get('never',0)
              and delta==new.get('quality',0)-old.get('quality',0)>=0,'prefix attribution accounting')
        if delta:
            attribution.append(dict(frame=i,short_counts=old,full_counts=new,
                                    hard_to_quality_cell_visits=delta,missing=r['missing']))
        groups = dict(stamp_ns=ns==r['stamp_ns'],source_sha256=q['input_sha256']==r['source_sha256'],
                      bracket=q['bracket']==r['bracket_ns'],base_matrix=error<1e-9,
                      grid_sha256=c['grid_sha256']==r['grid_sha256'],body=q['pose_cells']==r['body'],
                      missing=sum(old.values())==r['missing'],
                      measured=c['measured']==r['measured'],scored=c['scored']==r['scored'],
                      status=q['status']==r['status'],why=q['why']==r['why'],ingress=q['ingress_accepted']==r['ingress'],
                      failure_categories={('historical_hard' if k=='hard' else k):v for k,v in q['missing_by_source'].items()}
                                         ==r['failure_categories'])
        for key in TOPICS:
            left = full['series'][key][r['stamp_ns']]
            right = short['series'][key][ns]
            excluded = ('received_ns','map_ms','planner_ms')
            groups['topic_'+key] = all(left.get(k)==right.get(k) for k in (set(left)|set(right))-set(excluded))
            if key=='navigation_status':
                timing.update(k for k in ('map_ms','planner_ms') if left[k]!=right[k])
        for k,ok in groups.items():
            if not ok:
                differences[k].append(i)
    a,b = full['files'],short['files']
    common = set(a)&set(b)
    return dict(run=SHORT.name,frames=64,matched=not differences,different_frames=dict(differences),
                input_pose_grid_plan_and_missing_total_equal=not (set(differences)-{'failure_categories'}),
                category_differences=attribution,classifier_sha256=classifier_sha256,
                hard_to_quality_cell_visits=sum(d['hard_to_quality_cell_visits'] for d in attribution),
                attribution_scope='短包先归类累计 hard，再查当前 ob。长包依次查当前 hard、当前 ob、历史 hard。'
                                  '前 64 帧车体下当前 hard 为零。重叠项由短包的 hard 计入长包的 quality，'
                                  '按格次计数，未回填历史或改写原分类。',
                fields_checked=list(groups),max_abs_base_matrix_error=max_pose_diff,
                common_source_count=len(common),changed_common_sources=sorted(k for k in common if a[k]!=b[k]),
                full_only_sources=sorted(set(a)-set(b)),prefix_only_sources=sorted(set(b)-set(a)),
                timing_differences=dict(timing),reconstructed_odom_cdr_equal_reported=dual['reconstructed_odom_cdr_equal'],
                scope='直接对照两轮前 64 帧，排除墙钟接收时间及处理耗时。原包里程计与回放发布的里程计不是同一消息。'
                      '比较插值位姿和 HT 序列化摘要，未声称两轮发布的里程计字节相同。')


def audit():
    full,short = archive(FULL,667),archive(SHORT,64)
    raw,source = raw_bag(read(FULL/'preflight.json'))
    rows,transitions,snapshots = full_frames(full,raw,source)
    comp = compare64(full,short,rows)
    ref,time = full['independent'],read(FULL/'timeline.json')
    hist = Counter()
    for r in rows:
        hist.update(r['failure_categories'])
    codes = dict(Counter(r['why'][0] for r in rows if r['why']))
    intervals = [q['dt_ns'] for q in rows[1:]]
    valid = [r for r in rows if r['ok']]
    windows_out = {k:windows(rows,lambda r:r[k]) for k in ('body_complete','ingress','locked','ok')}
    windows_out['valid_path'] = windows_out.pop('ok')
    for k in ref['states']:
        windows_out[k] = windows(rows,lambda r:r['status']==k)
    for k in hist:
        windows_out[k] = windows(rows,lambda r:k in r['failure_categories'])
    last = rows[-1]
    totals = dict(frames=len(rows),same_stamp_acks=len(rows),sensor_seconds=last['t_s'],
                  xy_polyline_m=last['xy_path_m'],xyz_polyline_m=last['xyz_path_m'],net_xy_m=hypot(last['x'],last['y']),
                  delta_ns_min_median_max=[min(intervals),median(intervals),max(intervals)],states=ref['states'],
                  body_complete=windows_out['body_complete']['frames'],ingress=windows_out['ingress']['frames'],
                  locked=windows_out['locked']['frames'],valid_paths=len(valid),
                  valid_path_frames=[r['frame'] for r in valid],failure_cell_visits=dict(hist),first_failure_code=codes,
                  final_measured_m2=last['measured_m2'],final_untraversed_m2=last['untraversed_m2'],
                  ack_ms_median=median(r['process_to_ack_ms'] for r in rows),max_ack_ms=max(r['process_to_ack_ms'] for r in rows))
    check(time['capture_sha256']==full['hashes']['capture.jsonl'] and time['status']==totals['states']
          and all(time[key]==totals[key] for key in ('first_failure_code','failure_cell_visits'))
          and all(abs(totals[k]-time[k])<1e-8 for k in ('xy_polyline_m','net_xy_m'))
          and time['trajectory_sensor_seconds']==last['t_s'] and all(
              v['ranges']==windows_out[k]['ranges'] and v['frames']==windows_out[k]['frames']
              for k,v in time['events'].items()) and all(ref[k]==totals[k] for k in
              ('body_complete','ingress','locked','valid_paths','failure_cell_visits'))
          and full['summary']['measured_m2']==last['measured_m2']
          and full['summary']['undriven_m2']==last['untraversed_m2'],'derived summary discrepancy')
    paths = []
    for r in valid:
        ns = r['stamp_ns']
        paths.append(dict(frame=r['frame'],stamp_ns=ns,**{k:full['series'][k][ns] for k in ('path','global_path','goal')},
                          receipt=full['series']['navigation_status'][ns]))
    return dict(run=FULL.name,frames=rows,totals=totals,windows=windows_out,transitions=transitions,snapshots=snapshots,
                valid_paths=paths,comparison64=comp,source=source,model=full['model'],topic_counts=full['counts'],
                input_sha256={FULL.name:full['hashes'],SHORT.name:short['hashes']},
                scope='原包固定轨迹回放，无仿真先验，无实车执行。只读三种原始消息，直接核验点云载荷 SHA-256、'
                      '静态变换、ENU 插值位姿与同戳回执。时间为首个有效扫描起的传感器时间，帧区间从 1 起且含两端。'
                      '体下支撑和缺测分类取独立监听记录，不回填历史、不重算规划。measured、scored 为当前局部格数，'
                      'measured_m2 是累计实测面积。窗口按条件独立统计，类别可能重叠。仅四帧保留完整 HT CDR。'
                      '路径记录仅含首尾、长度与位姿数等摘要，不能还原所有中间路径点。')


if __name__=='__main__':
    report = audit()
    OUT.write_text(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2)+'\n')
    print(report['totals'])
    print('prefix differences',report['comparison64']['different_frames'])
    print(OUT,digest(OUT))
