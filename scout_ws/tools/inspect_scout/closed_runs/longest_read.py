"""Read sealed Tunnel longest and signed guarded reference. No search or ROS.
The v516 geometric support and score keys below are independent integer enumerations
for this recorded axial motion. No suffix replay or extrapolation is performed."""
from pathlib import Path
import sys,os,struct,math,json,zipfile
from collections import Counter
from itertools import groupby
from tail_read import filehash,read,rows,packet,txt,stamp,path_info,near,samepose,digest,N,NS,R
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from sensor_run import command
E=Path(__file__).resolve().parents[3]/'evidence'
S=E/'sim/longest_01';X=E/'exploration/longest_results_01'
D=R.parent/'tunnel120_longest01/longest';G=R/'guarded'
OUT=E/'visual/tunnel_longest';OUT.mkdir(exist_ok=True)
PIN='df6480169f453f8ed5a2dfbae98fe39cba35f76ccd71d124c303e771157af7d2'
CMP='6d797eb8479e0ee95a5e2c297b1ce690500920d72ab4852c35fc22122eac84db'
REF='71bb55671b33f4c38667c5a68933a108e59dfa89dc3c91f5245e95a33eeda590'
VIS='b7a22457c364bfd5a895c0323d773df3c671ace4cdea812846479be62c698dd8'
GAP=[(-93,y) for y in range(-33,-14)]
K=(75,3)
V=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1),(-1,0),(-2,-1),(-1,-1),(-1,-2),(0,-1),(1,-2),(1,-1),(2,-1))
def sha(obj):
    return digest(json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False).encode())
def wire(d):
    w=read(d/'wire.json');assert w['complete'] and not w['loss'] and not w['invalid'] and w['count']==N
    packets={k:{} for k in ('path','actions','navigation_status')}
    feedback=[]
    with zipfile.ZipFile(d/'wire.zip') as z:
        for m in w['messages']:
            topic=m['topic'].rsplit('/',1)[-1];b=packet(z,m);ns=m['stamp_ns']
            if topic=='execution_status':
                feedback.append(txt(b));continue
            v,r=divmod(ns,NS);assert not r and 1<=v<=N and v not in packets[topic]
            if topic=='path':
                assert stamp(b)==ns
                packets[topic][v]=(path_info(b,True)[3],m['sha256'])
            else:
                a=txt(b);assert a['version']==v and a['plan_ns']==a['stamp_ns']==ns
                packets[topic][v]=a
    assert all(len(a)==N for a in packets.values()) and feedback==rows(d/'feedback/published_feedback.jsonl')
    return packets,feedback
def reconstruct(r):
    # The original relay tail is an intention, never an issued Path.
    x,y,h,g=r['end'];points=[[x,y]]
    for c in r['tail']:
        if c in '+-': h=(h+(1 if c=='+' else -1))%16
        else:
            assert c in 'FR';g=1 if c=='F' else -1;dx,dy=V[h];x+=g*dx;y+=g*dy
        points.append([x,y])
    assert [x,y,h,g]==r['remote']
    return dict(issued_cut=r['end'],remote=r['remote'],head_ticks=r['ticks'],tail_ticks=r['left_ticks'],
                whole_ticks=r['whole_ticks'],unsent_word=r['tail'],unsent_grid=points)
def source():
    assert filehash(X/'longest.json')==filehash(S/'longest_review.json')==PIN
    assert filehash(X/'comparison.json')==CMP
    assert filehash(E/'sim/tail_01/guarded_review.json')==filehash(E/'exploration/tail_results_01/guarded.json')==REF
    assert filehash(E/'visual/tail_three_prep/tail_data.json')==VIS
    signed=read(X/'longest.json');f=signed['frozen_report'];c=read(X/'comparison.json')
    assert signed['scored'] and f['primary_eligible'] and not f['problems'] and signed['arm']=='longest'
    assert c['external_sha256']['official_and_independent']==PIN and c['external_sha256']['reference']==REF
    assert all(filehash(S/p)==h for p,h in signed['sidecars'].items())
    after=read(S/'relay_longest_after.json')
    assert after['host_empty'] and after['lock_free'] and len(after['started'])==7 and not after['issues']
    seal=read(D/'feedback/seal.json');h={**after['files'],**seal['files'],**seal['consumer']['files']}
    assert h['wire.zip']==f['wire']['archive_sha256'] and h['rejection_cdr.zip']==f['observations']['archive_sha256']
    assert all(filehash(D/name)==s for name,s in h.items())
    terminal=read(D/'feedback/terminal.json')
    assert terminal['locked'] and not terminal['motion_issued'] and terminal['frames']==N and not terminal['path_poses']
    old=read(E/'visual/tail_three_prep/tail_data.json')['arms']['guarded']
    for name in ['feedback/trajectory.jsonl','consumer_cdr.json','wire.zip','wire.json','feedback/published_feedback.jsonl']:
        assert filehash(G/name)==old['hashes'][name]
    return f,c,h,old
def controls(f,c,h,old):
    w,feedback=wire(D);wg,_=wire(G)
    assert len(feedback)==f['wire']['execution_count']==2925
    tr=rows(D/'feedback/trajectory.jsonl');ot=rows(G/'feedback/trajectory.jsonl');journal=rows(D/'planning_order.jsonl')
    js=[t for t in journal if t['kind']=='issued']; joins=[t for t in journal if t['kind']=='join']
    assert len(js)==len(joins)==len(tr)==len(ot)==N
    ix,ob,go=[read(p)['frames'] for p in [D/'consumer_cdr.json',D/'rejection_cdr.json',G/'consumer_cdr.json']]
    frames=[]; key={};identities=set(); review=[]; first={};arr=[];stops=[];paths={};gates={}
    for v,(e,j,b,ee) in enumerate(zip(tr,js,joins,ot),1):
        ns=v*NS; nskey=str(ns);n=w['navigation_status'][v];a=w['actions'][v];p,ph=w['path'][v];s=j['study']
        assert n['version']==j['version']==s['version']==v and n['map_ns']==j['ns']==b['ns']==e['stamp_ns']==ee['stamp_ns']==ns
        assert n['status']==s['status'] and n['ok']==s['ok']==a['ok'] and a['word']==n['word']
        pose=[e[t] for t in ('x','y','yaw')];pos_old=[ee[t] for t in ('x','y','yaw')]
        assert samepose(pose,e['odom_xyyaw']) and samepose(pose,n['measured_pose'])
        assert len(p)==n['path_poses'] and bool(p)==n['ok']
        if p:assert samepose(p[0],pose) and samepose(p[-1],n['target'])
        for name in ('ht','odom'):
            topic='/scout/'+name;m=ix[nskey][topic];o=ob[nskey][topic];z=go[nskey][topic]
            assert m['sha256']==o['sha256']==b['hashes'][name] and m['stamp_ns']==o['stamp_ns']==ns
            if m['sha256']!=z['sha256']:first.setdefault(name,v)
        if ph!=wg['path'][v][1]:first.setdefault('path',v)
        if e['cloud_sha256']!=ee['cloud_sha256']:first.setdefault('cloud',v)
        if not samepose(pose,pos_old):first.setdefault('pose',v)
        if n['measured_cells']!=old['frames'][v-1]['cells']:first.setdefault('cells',v)
        assert samepose(pos_old,old['frames'][v-1]['pose'])
        act=None
        if v<N:
            y=tr[v];q=[y[t] for t in ('x','y','yaw')];ds,da=y['signed_m'],y['turn_rad'];act=[ds,da]
            assert y['source_version']==v and y['nav_ack_ns']==y['source_plan_ns']==ns and n==y['source_status']
            assert n['issue_binding']==s['issue_binding'] and n['issue_binding']['version']==v
            identities.add(n['issue_binding']['issue_id'])
            assert samepose(q,[pose[0]+ds*math.cos(pose[2]),pose[1]+ds*math.sin(pose[2]),pose[2]+da])
            assert math.dist(command(pose,p,int(len(p)>1))[1:],act)<1e-7,(v,p[:2],act)
            if not n['ok']:
                assert ds==da==0 and y['state']=='stopped' and not p and n['decision_causes']==['no_positive_gain_within_budget']
                stops.append(v)
            if [ot[v]['signed_m'],ot[v]['turn_rad']]!=act:first.setdefault('act',v)
            if v>=516:
                assert not n['executed_prior_cells']
                if ds:assert near(ds,-.04) and da==0
        else: assert not p and not n['ok'] and s['issue_binding'] is None and s['status']=='terminal_observation'
        if e['state']=='reached':arr.append(v)
        frame=dict(v=v,pose=pose,action=act,readback=e['state'],valid=n['ok'],status=n['status'],cells=n['measured_cells'],
                   direct=n.get('direct'),veto=n.get('veto'),scored=n.get('scored'),decision=s['decision_id'],
                   path_count=len(p),path_sha256=ph,ht_sha256=b['hashes']['ht'],odom_sha256=b['hashes']['odom'])
        frames.append(frame)
        if s.get('remote_recheck'):
            r=s['remote_recheck'];assert r['v']==v and r['rechecked_not_authorized'] and r['remote']==[72,-22,8,-1]
            review.append([v,r['tail_replay_ok'],r['tail_reason'],r['tail_key']])
        if 516<=v<=624:
            z=s['recovery'];assert z and z['source']==v and z['expiry']==625 and s['decision_id'] is None
            assert z['kind']==('first_cut' if v==516 else 'carry_cut' if v<=518 else 'resume_original' if v<=623 else 'finish')
            assert z['granted_end']==(107 if v<519 else 108) and z['proof']['ok'] and z['inverse']['ok']
            if 517<=v<=623:assert z['original_check']['ok']==(v>=519)
        if v in (475,515,516,517,518,519,555,606,616,617,623,624,625,681,684,685,686,1201):
            key[v]=dict(path=p,target=n['target'],word=n['word'],path_m=n['path_m'],tail_review=s['tail_review'],gate_events=n.get('relay_gate_events'),
                        incoming_prior=n.get('executed_prior_cells'),planned_prior=n.get('swept_prior_cells'),prior_gates=n.get('prior_gates'),
                        recovery=s['recovery'],end=s['recovery_end'],causes=n.get('decision_causes'),ht=b['hashes']['ht'])
        if v in (475,625):paths[v]=reconstruct(n['relay'])
    assert first==dict(path=516,act=516,pose=517,ht=517,odom=517,cloud=517,cells=606),first
    assert not wg['path'][516][0] and not wg['navigation_status'][516]['ok']
    assert len(identities)==1200 and stops==list(range(685,1201))
    assert arr==f['wire']['arrivals']==[22,63,86,150,254,368,475,625] and f['metrics']['nonrecovery_arrivals']==arr[:-1]
    assert [r[0] for r in review]==list(range(516,626))
    ranges=[]
    for reason,gg in groupby(review,key=lambda r:r[2]):
        g=list(gg);ranges.append([g[0][0],g[-1][0],reason]);assert all(r[1]==(reason is None) for r in g)
    assert ranges==[[516,544,'unknown'],[545,554,'no_score'],[555,616,None],[617,625,'latched_low']]
    assert key[516]['word']=='R'*107 and key[515]['word']=='R'*109 and key[519]['word']=='R'*105
    assert key[516]['recovery']['parent']['word']=='R'*108 and key[516]['recovery']['eligible']==107
    assert key[516]['recovery']['first_denial']==108 and key[516]['gate_events'][0]['key']==[-93,-33]
    assert key[685]['gate_events'][0]['key']==[75,3] and key[685]['gate_events'][0]['section']=='intent'
    assert key[685]['tail_review']['head_reason'] is None and key[685]['tail_review']['direct_stop_return'] is True
    assert key[516]['tail_review']['head_reason']=='remaining_route_invalid' and key[516]['tail_review']['direct_stop_return'] is None
    assert all(key[v]['tail_review']['tail_reason']=='tail_unknown' for v in (516,685))
    assert key[625]['end']['result']=='confirmed_arrival' and key[625]['end']['moved']==108
    paid=[t for t in feedback if t.get('source_version')==624]
    assert [x['stamp_ns'] for x in paid]==[624*NS,625*NS] and all(x['state']=='reached' and x['issue_binding']==js[623]['study']['issue_binding'] for x in paid)
    assert sum(bool(r['action'][0]) for r in frames[515:684])==168 and frames[623]['action']==[0,0]
    assert all(near(r['action'][0],-.04) for r in frames[515:623]+frames[624:684])
    assert all(near(r['pose'][1],-.96) and near(abs(r['pose'][2]),math.pi) for r in frames[515:])
    assert near(sum(abs(r['action'][0]) for r in frames[:-1]),c['longest']['all_intervals']['distance_m'])
    assert all(t['control']==[0,0] for t in old['frames'][515:-1])
    assert near(sum(abs(t['control'][0]) for t in old['frames'][:-1]),c['guarded']['all_intervals']['distance_m'])
    return dict(frames=frames,events=key,remote_rechecks=review,review_runs=ranges,relay=paths,first=first,
                recovery_receipts=paid,arrivals=arr,ordinary_arrivals=arr[:-1],reference=c['guarded'],new=c['longest'],
                approval=PIN,comparison=CMP,reference_sha256=REF,reference_visual=VIS,archive=str(D),archive_sha256=h),ix
def grid_scan(d,ix,f):
    layers=('h','ph','me','v','ob','hard','fresh','expired',*(f's{i}' for i in range(8)))
    size=1024;offset=size//2
    def blank(dtype=bool): return np.zeros((size,size),dtype=dtype)
    seen,direct,hard,veto,scored=[blank() for _ in range(5)]
    score4=blank('f4');score4.fill(np.nan)
    lastme=blank('i2'); additions=[];sample={};maps={};gaps={};sig={}
    def where(t):return (offset-t[0],offset-t[1])
    def tile(v,a,b,c,e):
        # Convert world evidence into compact horizontal runs. Zero remains genuinely empty.
        s=np.s_[offset-b:offset-a+1,offset-e:offset-c+1]
        xy=np.where(veto[s],3,np.where(direct[s],1,np.where(seen[s],2,0)))[::-1,::-1].T
        runs=[]
        for j,row in enumerate(xy,c):
            i=a
            for k,g in groupby(row):
                length=len(list(g))
                if k:runs.append([j,i,i+length-1,int(k)])
                i+=length
        maps[v]=dict(bounds=[a,b,c,e],runs=runs)
    def proof(v,x0,x1,m):
        # For this 0.04 m axial drive the closed-cell sweep has half-extents 12 and 9 cells.
        body=[(x,y) for x in range(x0-12,x1+13) for y in range(-33,-14)]
        gates=[(x-12,-24,4,50) for x in range(x0,x1+1)]
        missing=[xy for xy in body if not direct[where(xy)]]
        values=[float(score4[where(k)]) if scored[where(k)] else None for k in gates]
        assert all(s is not None and s>=.5 for s in values)
        if m:
            for field,val in [('support',len(body)),('gates',len(gates)),('support_sha256',sha(body)),('gate_sha256',sha(gates))]:
                assert m[field]==val,(v,field,m[field],val)
            assert not missing and m['ok']
        return dict(v=v,start=x0,finish=x1,support=len(body),missing=missing,keys=len(gates),gate_min=min(values),
                    gate_first_last=[gates[0],gates[-1]],support_hash=sha(body),keys_hash=sha(gates))
    with zipfile.ZipFile(D/'consumer_cdr.zip') as z:
        assert len(z.infolist())==N*2
        for r in d['frames']:
            v=r['v'];ns=v*NS;meta=ix[str(ns)]
            od=packet(z,meta['/scout/odom']);b=packet(z,meta['/scout/ht'])
            assert stamp(b)==stamp(od)==ns and len(od)==724 and len(b)==3718472
            x,y,_,_,_,qz,qw=struct.unpack_from('<7d',od,44)
            assert samepose(r['pose'],[x,y,2*math.atan2(qz,qw)])
            s,lx,ly,cx,cy=struct.unpack_from('<5d',b,20);ax,ay=round(cx/.04),round(cy/.04)
            assert near(s,.04) and near(lx,9.64) and near(ly,9.64) and abs(x-.04*ax)<=.020001 and abs(y-.04*ay)<=.020001
            assert struct.unpack_from('<I',b,100)[0]==16 and b[-4:]==bytes(4)
            pos=104
            for label in layers:
                n=struct.unpack_from('<I',b,pos)[0];pos+=4
                assert b[pos:pos+n]==label.encode()+b'\x00'
                pos=(pos+n+3)//4*4
            def layer(i):
                p=324+232388*i;assert struct.unpack_from('<I',b,p-4)[0]==241**2
                return np.frombuffer(b,dtype='<f4',count=241**2,offset=p).reshape(241,241).T
            ph,me,valid,ob,ha,fr,exp=[layer(i)>.5 for i in range(1,8)]
            assert not np.any(me&(~ph|ob)) and not np.any(fr&~me) and not np.any(ha&~ob)
            i,j=offset-ax-120,offset-ay-120;w=np.s_[i:i+241,j:j+241]
            if v>=516:
                for xi,yi in zip(*np.nonzero(me&~seen[w])):
                    additions.append([v,int(ax+120-xi),int(ay+120-yi),bool(fr[xi,yi])])
            hard[w]|=ha
            veto[w]&=~fr;veto[w]|=ob|hard[w]
            direct[w]=me&~veto[w];seen[w]|=me
            lastme[w][me]=v;scored[w]=valid&ph&~ob;score4[w]=layer(12)
            assert np.count_nonzero(seen)==r['cells']==f['observations']['cell_counts'][v-1],v
            def probe(xy):
                ii,jj=ax+120-xy[0],ay+120-xy[1];at=where(xy)
                inside=0<=ii<241 and 0<=jj<241
                masks={k:bool(m[ii,jj]) for k,m in zip(layers[1:8],(ph,me,valid,ob,ha,fr,exp))} if inside else None
                return dict(xy=xy,masks=masks,direct=bool(direct[at]),last_me=int(lastme[at]),seen=bool(seen[at]),veto=bool(veto[at]))
            if v in (20,22,330,515,516,517,518,519,520,544,545,554,555,606,616,617,624,625,681,684,685,686,1201):
                sample[v]=dict(center=[ax,ay],gap=[probe(t) for t in GAP],K=probe(K),
                        direct=int(direct.sum()),veto=int(veto.sum()),scores=int(scored.sum()))
            if v<N:
                assert [np.count_nonzero(t) for t in (direct,veto,scored)]==[r['direct'],r['veto'],r['scored']],v
            if v in (516,519,685):
                tile(v,*((-238,-78,-60,12) if v!=685 else (-245,125,-81,105)))
            if v==516:
                rec=d['events'][v]['recovery']
                sig['cut']=proof(v,-213,-106,rec['proof']);sig['original']=proof(v,-213,-105,None)
                assert sig['original']['missing']==GAP
                assert all(rec['inverse'][k]==rec['proof'][k] for k in ('support_sha256','gate_sha256','ticks'))
                assert rec['inverse']['ok']
            if v==519:
                rec=d['events'][v]['recovery'];sig['extension']=proof(v,-210,-105,rec['proof'])
            if v in (516,517,518,519):
                gaps[v]=[p['xy'][1] for p in sample[v]['gap'] if p['masks']['me'] and p['masks']['fresh']]
            if v in (516,685):print('v',v,'gap',gaps.get(v),'K',sample[v]['K'],flush=True)
    assert len(additions)==2 and [p[0] for p in additions]==[606,681]
    assert all(k['last_me']==330 and k['direct'] and k['masks'] is None for k in sample[515]['gap'])
    assert all(k['seen'] and not k['direct'] and not k['veto'] and not any(k['masks'].values()) for k in sample[516]['gap'])
    assert [len(gaps[i]) for i in (516,517,518)]==[0,0,15] and len(set(gaps[519])-set(gaps[518]))==4
    assert all(k['direct'] for k in sample[519]['gap'])
    assert sample[684]['K']['masks'] is None and sample[684]['K']['direct']
    assert not any(sample[685]['K']['masks'].values()) and sample[685]['K']['seen'] and not sample[685]['K']['direct']
    assert d['new']['last_m2']==d['frames'][-1]['cells']/625 and d['reference']['last_m2']==d['frames'][515]['cells']/625
    twice=sum(r['cells'] for r in d['frames'][:-1])+sum(r['cells'] for r in d['frames'][1:])
    assert twice==f['metrics']['twice_cell_sum'] and near(twice/12500,d['new']['integral_m2_s'])
    assert near(sum(abs(r['action'][0]) for r in d['frames'][515:-1]),6.72)
    d.update(sample=sample,world_maps=maps,proof=sig,additions=additions,raw_fresh_y=gaps,twice_cell_sum=twice)
    print('new',additions,'proof',sig,flush=True)
def main():
    assert __debug__ and len(os.listdir('/proc/self/task'))==1
    f,c,h,old=source();d,ix=controls(f,c,h,old)
    print('wire and controls verified',d['first'],flush=True)
    grid_scan(d,ix,f)
    d['scope']=['1201 source maps, 1200 controls, 2925 feedback CDR. HT and odometry decoded from the consumer, matched to the receiver archive and index.',
                'Reference guarded from a separate previously signed run. No cross-run imputation or planning.',
                'World maps use integer cell centres and row spans [y,x0,x1,class]. 0 no evidence, 1 direct, 2 formerly measured, 3 veto.',
                'The on-robot remote check is an unauthorized evaluation from the old cut, never a controller input.',
                'v516 and v519 proof digests checked by direct closed-cell enumeration for the recorded axial reverse motion only.']
    fn=OUT/'data.json';fn.write_text(json.dumps(d,ensure_ascii=False,separators=(',',':'),allow_nan=False)+'\n')
    print(filehash(fn))
if __name__=='__main__':main()
