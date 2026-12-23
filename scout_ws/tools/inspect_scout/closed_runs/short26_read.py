"""Read only the signed Short26 six-topic archive and its paired HT/odometry.
No middleware, point-cloud sidecar, planning or inference. Run without -O.
"""
import math,json,os,struct,sys,zipfile
from pathlib import Path
from itertools import groupby
from collections import Counter
from tail_read import filehash,read,rows,stamp,packet,txt,path_info,near,samepose,NS
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from sensor_run import command
E=Path(__file__).resolve().parents[3]/'evidence'
S=E/'sim/short26_01'
O=E/'visual/short26'
A='9198117af0cc4d5968063b7bdaa565fb7e762e4f5e2f3457f3f16e023ace060d'
D=Path('/mnt/data/scout_research_20261219/sim77/indoor_short26_main01')
N=888
def inputs():
    assert filehash(S/'audit.json')==A
    a=read(S/'audit.json');h=read(S/'host_after.json');rel=read(S/'admission_after.json')
    assert a['root']==h['root']==str(D) and a['ok'] and not a['arrived'] and not a['issues']
    assert a['dual']['archive']['received']==6223 and a['dual']['matched_packets']==2*N
    assert rel['host_after_sha256']==filehash(S/'host_after.json') and rel['admission_and_release_verified']
    assert h['known_pids_gone'] and h['lock_test'] and not h['still_present'] and len(h['tracked_pids'])==7
    assert filehash(S/'registered.json')==a['registration_sha256']
    required=['wire.zip','wire.json','consumer_cdr.zip','consumer_cdr.json','rejection_cdr.zip','rejection_cdr.json',
              'feedback/trajectory.jsonl','feedback/published_feedback.jsonl','feedback/terminal.json','result.json','released.json']
    hashes={name:filehash(D/name) for name in required}
    assert all(a['file_sha256'][k]==v for k,v in hashes.items())
    res=read(D/'result.json')
    assert res['terminal_verified'] and not res['arrived'] and res['trigger']=='eight consecutive rejected decisions'
    return a,hashes,res
def decode_wire():
    w=read(D/'wire.json');assert w['complete'] and w['count']==N and not w['invalid'] and not w['loss']
    msgs={k:{} for k in ['actions','navigation_status','path']};fb=[];ph={}
    with zipfile.ZipFile(D/'wire.zip') as z:
        for m in w['messages']:
            topic=m['topic'].split('/')[-1];b=packet(z,m)
            v,r=divmod(m['stamp_ns'],NS);assert not r and 1<=v<=N
            if topic=='execution_status':
                o=txt(b);assert o['stamp_ns']==v*NS;fb.append(o);continue
            assert v not in msgs[topic]
            if topic=='path':
                assert stamp(b)==v*NS
                o=path_info(b,True)[3];ph[v]=m['sha256']
            else:
                o=txt(b);assert o['version']==v and o['stamp_ns']==o['plan_ns']==v*NS
            msgs[topic][v]=o
    assert len(fb)==1783 and fb==rows(D/'feedback/published_feedback.jsonl')
    assert all(len(v)==N for v in msgs.values())
    return msgs,fb,ph
def controls(a):
    goal=a['geometry']['goal_xyyaw']
    gate=a['geometry']['gate_x0_x1_y0_y1']
    tr=rows(D/'feedback/trajectory.jsonl');end=read(D/'feedback/terminal.json')
    assert len(tr)==N and end['locked'] and not end['motion_issued'] and end['source_version']==N
    msgs,fb,ph=decode_wire();ps=msgs['path']
    poses=[[r[k] for k in ('x','y','yaw')] for r in tr]
    receipts={}
    for r in fb:
        v,rem=divmod(r['stamp_ns'],NS);assert not rem and samepose(poses[v-1],r['entity_xyyaw'])
        if r.get('source_version')==v-1:
            assert r['nav_ack_ns']==(v-1)*NS and v not in receipts
            receipts[v]=r
    assert len(receipts)==N-1
    fs=[];new=[];picks={};counts=Counter();allturn=0.;dist=0.;prior=[]
    for v,x in enumerate(poses,1):
        n=msgs['navigation_status'][v];p=ps[v];act=msgs['actions'][v];state=tr[v-1]
        assert n['map_ns']==v*NS==state['stamp_ns'] and not n['at_final_goal']
        assert samepose(n['target'],goal) and samepose(x,n['measured_pose']) and samepose(x,state['odom_xyyaw'])
        assert n['word']==act['word'] and act['ok']==n['ok']==bool(p) and len(p)==n['path_poses']
        assert near(math.dist(x[:2],goal[:2]),n['remaining_goal_m'])
        if n['ok']:
            assert n['intermediate'] and samepose(p[0],x) and samepose(p[-1],n['planned_end'])
        if n['status']=='verified_prefix':
            new.append(v);picks[v]=p
        if v in (152,165,179,204,775,865,866,879,880,887,888):picks[v]=p
        motion=ctrl=None
        if v<N:
            r=tr[v];y=poses[v]
            assert r['source_version']==v and r['source_status']==n and r['nav_ack_ns']==r['source_plan_ns']==v*NS
            assert r['state']==receipts[v+1]['state']
            ds,da=r['signed_m'],r['turn_rad'];ctrl=[ds,da]
            assert samepose(y,[x[0]+ds*math.cos(x[2]),x[1]+ds*math.sin(x[2]),x[2]+da])
            assert math.dist(command(x,p,1 if len(p)>1 else 0)[1:],ctrl)<1e-8
            assert ds>=0 and ds*da==0
            motion='advance' if ds else 'ccw' if da>0 else 'cw' if da<0 else 'stopped'
            counts[motion]+=1;allturn+=abs(da);dist+=abs(ds)
            if not p:assert v>=880 and r['state']=='stopped' and ctrl==[0.,0.]
            else:assert v<880 and r['state']=='tracking'
            if n['executed_prior_cells']:prior.append(v)
        else:
            assert end['source_status']==n and not p and samepose(end['entity_xyyaw'],x)
        fs.append(dict(v=v,pose=x,readback=state['state'],action=ctrl,motion=motion,measured=n['measured_cells'],
            direct=n['direct'],veto=n['veto'],scored=n['scored'],status=n['status'],path_count=len(p),path_sha=ph[v],
            prefix=n['prefix_source'],planned_end=n['planned_end'],word=n['word'],remaining_m=n['remaining_goal_m'],
            prior_snapshot=n['executed_prior_cells'],target_stop=n['terminal_evidence']['state']))
    assert counts=={'ccw':217,'cw':217,'advance':445,'stopped':8} and prior==list(range(1,50))
    assert near(allturn,a['sweep']['absolute_turn_rad']) and near(dist,a['sweep']['distance_m'])
    assert Counter(f['status'] for f in fs)=={'verified_prefix':18,'revalidated':861,'no_verified_prefix':9}
    assert new==[1,37,55]+list(range(114,790,52))+[790,828]
    for v,w in zip(new,new[1:]+[880]):
        assert samepose(fs[v-1]['planned_end'],poses[w-1])
    for v in new[3:16]:
        assert fs[v-1]['word']=='++++'+'F'*24+'----' and len(ps[v])==33 and fs[v-1]['prefix']=='measured_hub'
    cycles=[]
    for v in range(152,776,52):
        pts=[poses[k-1] for k in [v,v+14,v+28,v+52]]
        assert all(samepose(x,[2.88,pts[0][1]+d,ang]) for x,d,ang in zip(pts,[0,0,0,.96],[math.pi/2,0,math.pi/2,math.pi/2]))
        assert [fr['motion'] for fr in fs[v-1:v+51]]==['cw']*14+['ccw']*14+['advance']*24
        assert all(near(fr['action'][0],.04) for fr in fs[v+27:v+51])
        cycles.append([v,v+14,v+28,v+52])
    assert len(cycles)==12
    assert all(near(x[0],3.84) and near(x[1],15.36) for x in poses[865:])
    assert all(not near(x[1],15.36) for x in poses[:865]) and all(f['motion']=='cw' for f in fs[865:879])
    assert all(samepose(y,[3.84,15.36,0]) for y in poses[879:]) and fs[879]['readback']=='tracking'
    note=math.dist(poses[-1][:2],goal[:2])
    assert near(min(fr['remaining_m'] for fr in fs),note) and near(a['geometry']['arrival']['xy_error_m'],note)
    gx0,gx1,gy0,gy1=gate
    assert all(not v['any_overlap'] for v in a['geometry']['shapes'].values())
    closest=min(math.hypot(max(gx0-x,x-gx1,0),max(gy0-y,y-gy1,0)) for x,y,h in poses)
    assert near(closest,23.75)
    return dict(frames=fs,paths=picks,issues=new,clockwise_then_back=cycles,by_motion=dict(counts),distance=dist,
                absolute_turn_rad=allturn,goal=goal,gate_after_only=gate,gate_min_centre_m=closest,
                end_error_m=note,receipts=len(receipts),receipt_messages=len(fb),first_last_positive_prior_snapshot=[prior[0],prior[-1]])
def scan(data):
    ix,rx=[read(D/name) for name in ('consumer_cdr.json','rejection_cdr.json')]
    assert all(i['complete'] and i['count']==N for i in [ix,rx])
    layers=['h','ph','me','v','ob','hard','fresh','expired']+['s'+str(i) for i in range(8)]
    # First array dimension decreases with world X, second with world Y.
    xoff,yoff=340,700
    def mask():return np.zeros((600,950),dtype=bool)
    seen,direct,hard,veto,scored=(mask() for i in range(5))
    other={};extreme=[];history=[];prev=0
    with zipfile.ZipFile(D/'consumer_cdr.zip') as z:
        assert len(z.infolist())==2*N
        for fr in data['frames']:
            v=fr['v'];ns=str(v*NS)
            m=ix['frames'][ns];r=rx['frames'][ns]
            for topic in ('/scout/ht','/scout/odom'):
                assert m[topic]['sha256']==r[topic]['sha256'] and m[topic]['stamp_ns']==r[topic]['stamp_ns']==int(ns)
            b=packet(z,m['/scout/ht']);od=packet(z,m['/scout/odom'])
            assert len(b)==3718472 and len(od)==724 and stamp(b)==stamp(od)==int(ns)
            fr['ht_sha']=m['/scout/ht']['sha256'];fr['odom_sha']=m['/scout/odom']['sha256']
            x,y,_,_,_,qz,qw=struct.unpack_from('<7d',od,44)
            assert samepose(fr['pose'],[x,y,2*math.atan2(qz,qw)])
            res,lx,ly,cx,cy=struct.unpack_from('<5d',b,20)
            ax,ay=round(cx/.04),round(cy/.04)
            assert near(res,.04) and near(lx,9.64) and near(ly,9.64) and abs(x-.04*ax)<.020001 and abs(y-.04*ay)<.020001
            assert struct.unpack_from('<I',b,100)[0]==16 and b[-4:]==bytes(4)
            pos=104
            for label in layers:
                n=struct.unpack_from('<I',b,pos)[0];pos+=4
                assert b[pos:pos+n]==label.encode()+b'\x00'
                pos=(pos+n+3)//4*4
            def layer(i):
                p=324+232388*i;assert struct.unpack_from('<I',b,p-4)[0]==241**2
                return np.frombuffer(b,dtype='<f4',count=241**2,offset=p).reshape(241,241).T
            ph,me,valid,ob,ha,frsh,exp=[layer(i)>.5 for i in range(1,8)]
            assert not np.any(me&(~ph|ob)) and not np.any(frsh&~me) and not np.any(ha&~ob)
            i,j=xoff-ax-120,yoff-ay-120;w=np.s_[i:i+241,j:j+241]
            assert min(i,j)>=0 and seen[w].shape==(241,241)
            hard[w]|=ha;veto[w]&=~frsh;veto[w]|=ob|hard[w]
            direct[w]=me&~veto[w];seen[w]|=me;scored[w]=valid&ph&~ob
            assert [int(np.count_nonzero(a)) for a in (seen,direct,veto,scored)]==[fr[k] for k in ('measured','direct','veto','scored')],v
            fr['new_me']=fr['measured']-prev;prev=fr['measured']
            if v in (152,166,180,204,776,828,866,880,888):
                xi,yi=np.nonzero(seen)
                other[v]=dict(measured=prev,direct=fr['direct'],me_in_window=int(np.count_nonzero(me)),
                          y_max_cell=int(yoff-yi.min()),xy_window=[ax-120,ax+120,ay-120,ay+120])
    # Preserve only the measured union, without filling walls, prior or negative space.
    xi,yi=np.nonzero(seen);xlo,xhi,ylo,yhi=map(int,[xoff-xi.max(),xoff-xi.min(),yoff-yi.max(),yoff-yi.min()])
    assert .04*yhi<data['gate_after_only'][2] and .04*yhi<data['goal'][1]
    runs=[]
    for y in range(ylo,yhi+1):
        a=np.flatnonzero(seen[:,yoff-y]);xx=xoff-a[::-1]
        if not len(xx):continue
        for g in np.split(xx,np.flatnonzero(np.diff(xx)>1)+1):
            runs.append([y,int(g[0]),int(g[-1])])
    assert sum(r-l+1 for y,l,r in runs)==prev
    data.update(runs_measured=runs,measured_bounds_cells=[xlo,xhi,ylo,yhi],samples=other,final_measured_m2=prev/625)
def main():
    assert __debug__ and len(os.listdir('/proc/self/task'))==1
    a,hashes,res=inputs();r=controls(a);print('wire/pose',r['by_motion'],r['issues'],flush=True)
    scan(r);r.update(audit=A,archive=str(D),files=hashes,elapsed_wall_s=res['elapsed_wall_s'],
            issued_intervals=N-1,task_s=(N-1)/10,grid_m=.04,
            scope='Signed six-topic record only. Cumulative raw me, no prior fill. Gate for post-run localization only.')
    O.mkdir(exist_ok=True)
    dst=O/'data.json';dst.write_text(json.dumps(r,ensure_ascii=False,separators=(',',':'),allow_nan=False)+'\n')
    print(r['measured_bounds_cells'],r['samples'],r['final_measured_m2'],filehash(dst))
if __name__=='__main__':main()
