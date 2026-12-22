"""The formal comparison is gated on two closed, identical four-arm reviews.
Independent receipt fields are read from relay_four_read.py. No re-planning.
"""
from datetime import datetime,timezone,timedelta
from itertools import combinations
from math import pi
import gzip,json
from relay_four_read import (ARMS,EXP,SIM,N,ROOT,OUT,PIN,read,release,stage,require,
                             approve,digest,save,rows)

NAME='relay120_four'
OUTPUT=OUT/(NAME+'.json')
PACK=OUT/(NAME+'_frames.json.gz')
SHANGHAI=timezone(timedelta(hours=8))

def sealed():
    files=[EXP/'four.json',SIM/'four_review.json']
    require(all(p.is_file() and p.stat().st_size for p in files),'Pending two four-arm releases: no comparison issued')
    h=digest(files[0])
    require(h==digest(files[1])=='61a5e81d6ed04d8bda7171413deb3e15f1141a01a8ee8f27163d68b8a585de2f','four-arm reviews differ')
    signed=read(files[0]);w=signed['frozen_report']
    require(signed['arm']=='four' and signed['scored'] and signed['identity']['trial']==str(ROOT)
        and signed['identity']['order']==ARMS and w['primary_complete'] and w['primary_order_confirmed'] and not w['missing']
        and set(w['arms'])==set(ARMS) and w['primary_deltas_m2_s'] is not None,'registration has not released formal comparison')
    require(all(w['arms'][k]==approve(k)[1] for k in ARMS),'single-arm reports changed')
    require(digest(files[0])==digest(files[1])==h,'review changed')
    return signed,w,h

def time_record():
    q=release();u=read(SIM/'reboot_20261222.json');r=read(SIM/'truncate_returned.json')
    s=q['checked_arms'][2];h=u['historical'];a=u['new_mutex']
    def date(ns):return datetime.fromtimestamp(ns/1e9,SHANGHAI).isoformat(timespec='milliseconds')
    def clock(k):return date(h['pidfd_exits'][k]['observed']['epoch_after_ns'])
    moments=dict(launch_exit=clock('launch'),simulation_release=s['simulation_released_at'],supervisor_return=date(r['wall_ns']),
        supervisor_exit=clock('supervisor'),reboot=u['current']['boot_local'],new_lock_acquired=a['acquired'],
        new_lock_released=a['unlocked'],host_check=s['host_checked_at'],final_release=q['released_at'])
    require(list(moments.values())==sorted(moments.values()) and s['arm']==r['arm']==u['arm']=='truncate'
        and r['rc']==0 and r['lock_still_held'] and h['mutex_held_at_supervisor_return']
        and h['exact_mutex_release_time'] is h['boot_id'] is h['lock_inode'] is None
        and q['current_mutex_ino']==a['identity']['ino'],'reboot and old exit must remain separate')
    return dict(times_utc8=moments,original_mutex_release=None,original_boot_id=None,original_lock_inode=None,
                held_at_supervisor_return=True,reboot_record_sha256=q['reboot_record_sha256'])

def first(a,b,key):
    return next((x['v'] for x,y in zip(a,b,strict=True) if key(x)!=key(y)),None)

def pair(a,b,receipt):
    x=a['frames'];y=b['frames']
    keys=dict(control=lambda z:z['actual'],position=lambda z:z['xyh'][:2],pose=lambda z:z['xyh'],
        ht=lambda z:z['cdr'][0],odom=lambda z:z['cdr'][1],path=lambda z:z['cdr'][2],
        actions=lambda z:z['cdr'][3],cloud=lambda z:z['cloud'],area=lambda z:z['measured'],
        input_pair=lambda z:z['cdr'][:2])
    d={k:first(x,y,fn) for k,fn in keys.items()}
    require(receipt['common_input'] and receipt['input_evidence_present']
        and receipt['first_changed_control_source']==d['control']
        and receipt['first_dispatch_fork']==d['path']==d['actions']
        and receipt['first_cdr']==d['input_pair'] and receipt['first_cloud']==d['cloud']
        and receipt['first_pose']==d['pose'],'comparison across first diverging command')
    if d['control'] is None:
        require(not any(d.values()) and receipt['common_relay_ledger'] and receipt['common_active_book'],
                'not eligible for a shared trace')
    else:
        require(d['control']==475 and d['position']==490 and d['pose']==476 and
            all(not d[k] or d[k]>475 for k in ['ht','odom','cloud']) and d['area'] is None,'verified fork')
    return dict(first_difference_v=d,signed_prefix=receipt,
        delta_distance_m=a['metric']['distance_m']-b['metric']['distance_m'],
        delta_reverse_m=a['metric']['reverse_m']-b['metric']['reverse_m'],
        delta_integral_m2_s=(a['metric']['twice_cell_sum']-b['metric']['twice_cell_sum'])/12500,
        delta_final_m2=(a['metric']['terminal_cells']-b['metric']['terminal_cells'])/625)

def arrival_evidence():
    p=ROOT/'arrival'/'feedback/trajectory.jsonl'
    source=rows(p);trials=[]
    for v in (475,502):
        n=source[v]['source_status'];a=n['relay'];book=n['relay_book']
        w=book['rows'];u=w[a['index']]
        # A station is XY. Heading and gear at its port may legitimately differ.
        compatible=[z for z in w if z['end'][:2]==u['end'][:2] and z['end'][2:]!=u['end'][2:] and
             z['remote'][:2]==u['remote'][:2] and
             all(z[k]==u[k] for k in ('intent_key','prefix_xy_sha256','tail_xy_sha256','path_set_sha256'))]
        require(len(compatible)==(1 if v==475 else 0) and len(set(book['picks'].values()))==1 and
            not any(z['left_ticks']<u['left_ticks'] and z['whole_ticks']<=u['whole_ticks'] for z in compatible),
            'arrival comparison scope')
        simple=lambda z:{k:z[k] for k in ('end','remote','left_ticks','whole_ticks','prefix_xy_sha256','tail_xy_sha256','path_set_sha256')}
        trials.append(dict(v=v,selected=simple(u),same_trace_different_pose=[simple(z) for z in compatible],
                           picks=book['picks'],strictly_better_alternative=False))
    return trials

def inputdata():
    if all(stage(k).exists() for k in ARMS):return {k:read(stage(k)) for k in ARMS}
    require(PACK.is_file() and OUTPUT.is_file() and digest(PACK)==read(OUTPUT)['raw_audit_sha256'],'run the raw reader first')
    return json.loads(gzip.decompress(PACK.read_bytes()))

def join():
    signed,w,h=sealed()
    sets=inputdata()
    for name,data in sets.items():
        rows1=data['frames'];sig=release()['checked_arms'][ARMS.index(name)]
        m=data['metric'];ref=w['arms'][name];z=ref['metrics']
        require(data['arm']==name and data['review_sha256']==sig['sha256']['review'] and data['closure']==ref['closure']
            and [u['v'] for u in rows1]==list(range(1,1202)) and [u['measured'] for u in rows1]==ref['observations']['cell_counts']
            and m['arrivals']==[22,63,86,150,254,368,475] and m['first_exit']==[180,198,199]
            and m['twice_cell_sum']==140971278 and m['terminal_cells']==65072 and m['last_growth']==307
            and m['integral_m2_s']==z['integral_m2_s'] and m['rest_intervals']==(727 if name=='baseline' else 695)
            and m['counts']['refusal']==(726 if name=='baseline' else 695) and
            all(u['actual']==[0.,0.] and u['path']==0 and u['kind']=='refusal'
                for u in rows1[474 if name=='baseline' else 505:-1]) and rows1[-1]['actual'] is None and rows1[-1]['path']==0,
            'actual trajectory and measurement facts')
        require(not m['cuts_reached'] and not m['pose_change_opportunities'] and not m['withdrawn_edges'],'no post-cut witness')
        if name!='baseline':
            require([u['version'] for u in data['selections']]==[475,502] and
                [u['version'] for u in data['revocations']]==[502,506] and
                [u['kind'] for u in rows1[474:505]]==['pivot']*14+['reverse']*17 and
                all(u['actual'][1]<0 for u in rows1[474:488]) and all(abs(u['actual'][0]+.04)<1e-10 for u in rows1[488:505])
                and all(s['ticks']==150 and s['remote_count']==15 and not s['local_gain'] for s in data['selections'])
                and [u['whole_gain'] for u in data['selections']]==[41,48] and
                [u['real_intervals'] for u in data['selections']]==[27,4] and
                len({u['intent'] for u in data['selections']})==1,'observed relay and tail losses')
    comp={}
    for a,b in combinations(reversed(ARMS),2):
        name=a+' minus '+b
        comp[name]=pair(sets[a],sets[b],w['prefix_comparisons'][name])
    for k,d in w['primary_deltas_m2_s'].items():
        require(d==comp[k]['delta_integral_m2_s']==0 and w['contrasts'][k]['comparable_input'],'primary delta')
    a=sets['rolling'];b=sets['baseline'];x=a['frames'];y=b['frames']
    require(all(z['reasons']==['no_positive_gain_within_budget'] for z in y[474:-1])
        and abs(x[474]['actual'][1]+.12)<1e-8 and
        all(next(z['v'] for z in arm['frames'] if z['measured']>=62500)==275
        and max(z['measured'] for z in arm['frames'])<125*625 for arm in sets.values()),
        'baseline cause, first control and crossing times')
    require(all(not z['actual'] or z['actual']==[0.,0.] for z in y[473:]) and y[473]['kind']=='arrival',
        'the rest interval includes the arrival confirmation')
    require(all(abs(i-j)<1e-8 for i,j in zip(x[-1]['xyh'],[-8.92,-.96,-pi],strict=True)) and
        all(abs(i-j)<1e-8 for i,j in zip(y[-1]['xyh'],[-9.60,-.96,-pi/2],strict=True)) and
        abs(a['metric']['distance_m']-b['metric']['distance_m']-.68)<1e-7 and
        abs(a['metric']['reverse_m']-b['metric']['reverse_m']-.68)<1e-7 and
        abs(a['metric']['rotation_rad']-b['metric']['rotation_rad']-pi/2)<1e-7 and
        len({u['measured_union_sha256'] for u in sets.values()})==1,'matched final area and travelled difference')
    info=dict(scope='Tunnel120 relay01, four closed simulations. Each policy once. No censored historical run.',
        root=str(ROOT),release_sha256=PIN,formal_review_sha256=h,study=w['study_sha256'],
        time_record=time_record(),arrival_choice=arrival_evidence(),
        registered_supplement={k:{name:row['metrics'][name] for name in
            ('retraced_m','time_to_area_s','no_growth','first_crossing','refusal_statuses')}
            for k,row in w['arms'].items()},
        raw_audit_sha256=None,primary_deltas_m2_s=w['primary_deltas_m2_s'],registered=w['contrasts'],pairwise=comp,
        all_arms={k:{t:v for t,v in z.items() if t!='frames'} for k,z in sets.items()},
        time_s=[i/10 for i in range(N)],common_measured_cells=[z['measured'] for z in x],
        traces={k:dict(arms=(ARMS[:1] if k=='baseline' else ARMS[1:]),xyyaw_m_rad=[t['xyh'] for t in seq],
                          issued_motion_m_rad=[t['actual'] for t in seq[:-1]],class_by_interval=[t['kind'] for t in seq[:-1]])
                for k,seq in [('baseline',y),('relay',x)]})
    encoded=json.dumps(sets,separators=(',',':'),ensure_ascii=False,allow_nan=False).encode()
    PACK.write_bytes(gzip.compress(encoded,compresslevel=4,mtime=0));require(gzip.decompress(PACK.read_bytes())==encoded,'pack')
    info['raw_audit_sha256']=digest(PACK)
    save(OUTPUT,info)
    print(OUTPUT,h,info['primary_deltas_m2_s'],comp['rolling minus baseline']['first_difference_v'])
    return info

if __name__=='__main__':join()
