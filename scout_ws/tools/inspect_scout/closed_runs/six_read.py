"""Tunnel193: join existing signed v32 and planar runs. No planning or new simulation."""
from collections import Counter
from math import sin,cos,dist,hypot,fsum,pi,degrees,remainder
from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
import json,sys
from plot_common import E,digest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from indoor391_map import read_wire
from sensor_run import command
OUT=E/'visual/tunnel193_six';OUT.mkdir(exist_ok=True)
G=E/'garage';H=G/'planar_host_01';T=G/'planar_reference_01/two_arm'
OLD=E/'visual/tunnel193_four.json'; TARGET=[-7.68,2.88,-pi/4]
NS=100000000;MEAN='planar_mean';PS=MEAN+'_ps16'
PIN={MEAN:'7d41a5266fae9ea3d411a1d455e88c0da175cfca16bbc677b27b87d88e76d1de',PS:'c502380f91cfd6fe4513f75017ded7e0296374d8e237c66e0ff06fbe9663f84c'}
TERM={MEAN:'89c179cf00ea36b040e34ac2ce437dde0fd7591435768c450b4b3c8a0d2de845',PS:'cc7c57922e332ad77aec06786b0bb3f4b00cfd48170bd4bb42c7222a17bbcca2'}
REF={}
def rd(p,expected=None):
    b=p.read_bytes();h=sha256(b).hexdigest()
    REF[str(p.relative_to(E) if p.is_relative_to(E) else p)]=h
    if expected:assert h==expected,p
    return list(map(json.loads,b.splitlines())) if p.suffix=='.jsonl' else json.loads(b)
def near(a,b):return abs(a-b)<1e-7
def same(p,q):return dist(p[:2],q[:2])<1e-7 and near(remainder(p[2]-q[2],2*pi),0)
def body(p):
    x,y,h=p
    return hypot(max(0,abs(x*cos(h)+y*sin(h))-.465),max(0,abs(y*cos(h)-x*sin(h))-.35))
def grab(z,m):
    blob=z.read(m['name']);assert sha256(blob).hexdigest()==m['sha256']
    return blob
def stats(rows):
    cmd=[r['command'] for r in rows]
    mov=[s for s,a in cmd if abs(s)>1e-8];rot=[a for s,a in cmd if abs(a)>1e-8]
    return dict(ticks=len(rows),reverse=sum(s<0 for s in mov),forward=sum(s>0 for s in mov),
        spin=len(rot),stationary=len(rows)-len(mov)-len(rot),travel_m=fsum(map(abs,mov)),reverse_m=-fsum(min(0,s) for s in mov),
        abs_deg=degrees(fsum(map(abs,rot))),net_deg=degrees(fsum(rot)))
def read_arm(k,old,h,term):
    new=k in PIN
    if new:
        af=rd(T/(k+'_after.json'),PIN[k]);v=af['verified']
        rc=rd(H/(k+'.receipt.json'));src=rd(H/(k+'.json'),rc['sha256'])
        term=rd(H/(k+'_terminal.json'),TERM[k])['proof'];details=src['arm']
        assert term['after']==rc['after']==PIN[k]==src['after_sha256'] and term['details_sha256']==rc['sha256']
        assert af['accepted'] and af['lock_released'] and af['GPU_use_released'] and rc['seven_absent'] and len(term['seven'])==7
        assert v['confirmed'] and v['goal']==TARGET and v['arm']==k and v['observer_odom_only']
        base=Path(v['origin']);wall=v['wall_launch'];work=v['counted_totals']
        assert not v['maintenance_interrupted_at'] and v['seal']=='882c5f187fd823d13d76df990fd4f345eac2b348acce315f4eeacf79f7a635ef'
        assert base.name=='tunnel193_'+k+'_pair01'
    else:
        info=old['arms'][k];details=h['arms'][k];term=term['proof'][k]
        m=info['metrics'];base=Path(info['source']);wall=m['wall_launch_s'];work=None
    tr=rd(base/'feedback/trajectory.jsonl',details['trajectory']);n=len(tr)-1
    assert digest(base/'feedback/gazebo_mesh.f64')=='80881a47c99a53126daa58214df365dac238c19de806ac5100d0451240ba59c8'
    assert term['terminal_source']==term['complete_paired_sources']==n and term['final_entity']==n+1
    assert term['final_controller_receipt'] is None and not term['post_sigint'] and term['unpaired_final_odom']
    assert not term['unexecuted_final_pair'] and not term['other_wire_ns']
    assert not details['tail']['after_sigint'] and details['tail']['controller_terminal_lock'] is None
    assert digest(base/'wire.zip')==details['status_zip_sha256']
    ix=rd(base/'wire_index.json');w=rd(base/'wire.json');obs=rd(base/'rejection_cdr.json')['frames']
    con=rd(base.with_name(base.name+'_consumer')/'consumer_cdr.json')['frames']
    assert w['incomplete']==[(n+1)*NS] and not w['pair_errors'] and not w['dropped']
    assert w['archived_messages']==2*n
    if new:
        for p in [base/'wire_index.json',base/'rejection_cdr.json',base.with_name(base.name+'_consumer')/'consumer_cdr.json']:
            assert digest(p)==af['files'][str(p.relative_to(base.parent))]
    rows=[];published={};last=[];wp=0
    with ZipFile(base/'wire.zip') as z:
        for i,(x,y) in enumerate(zip(tr,tr[1:]),1):
            ns=i*NS;ref=ix[str(ns)]
            p=x['odom_xyyaw'];q=y['odom_xyyaw'];ds,da=y['signed_m'],y['turn_rad'];act=[ds,da]
            status=read_wire(grab(z,ref['navigation_status']),'navigation_status',ns)[0]
            route=[[u,v,h] for u,v,_,h in read_wire(grab(z,ref['path']),'path',ns)[0]]
            assert status==y['source_status'] and i==status['version']==y['source_version'] and status['ok'] and status['search_profile']==k
            assert x['stamp_ns']==ns==status['map_ns']==status['plan_ns']==y['source_plan_ns']==y['nav_ack_ns'] and y['stamp_ns']==ns+NS
            assert same(p,[x['x'],x['y'],x['yaw']]) and same(p,status['measured_pose']) and same(q,[y['x'],y['y'],y['yaw']])
            assert same(q,[p[0]+ds*cos(p[2]),p[1]+ds*sin(p[2]),p[2]+da]) and not(ds and da)
            assert len(route)==status['path_poses']==len(status['word'])+1 and same(route[0],p) and same(route[-1],status['planned_end'])
            assert status['requested_goal']==TARGET
            if last!=route or x['state']!='tracking':wp=int(len(route)>1)
            wp,cd,ca=command(p,route,wp);last=route
            assert dist(act,[cd,ca])<1e-7
            ht,od=[obs[str(ns)][k0]['sha256'] for k0 in ('/scout/ht','/scout/odom')]
            assert [ht,od]==[con[str(ns)][k0]['sha256'] for k0 in ('/scout/ht','/scout/odom')]
            if i>=n-1:
                assert ht==term['sha'][str(i)+'/ht'] and od==term['sha'][str(i)+'/odom']
            source=[ht,od,x['cloud_sha256'],p,act,status['word']]
            if new:
                r=details['inputs'][i-1]
                assert source[:3]==r[:3] and same(source[3],r[3]) and dist(source[4],r[4])<1e-7 and source[-1]==r[-1]
            else:
                r=info['frames'][i-1]
                assert source==[r[s] for s in ['ht','odom','cloud','pose','command','word']] and ref['path']['sha256']==r['path']
            workrow=status['action_work'];assert workrow['requests']<=workrow['limit']==16384
            rows.append(dict(v=i,pose=p,command=act,after=q,ht=ht,odom=od,cloud=x['cloud_sha256'],word=status['word'],path=ref['path']['sha256'],
                kind=status['status'],at_goal=status['at_final_goal'],incoming_prior=status['executed_prior_cells'],counts=workrow,
                map_ms=status['map_ms'],plan_ms=status['planner_ms']))
            if status['status'] in ('verified_prefix','verified'):
                proof=None
                if new:
                    query=next(t for t in status['direct_search']['queries'] if t['status']=='verified' and t['word']==status['word'])
                    proof={s:query[s] for s in ('raw_sha256','xy_sha256','xy_nodes','xy_m','sight_status','sight_work')}
                published[i]=dict(v=i,path=route,target=status['planned_end'],path_m=status['path_m'],xy=proof)
    assert len(rows)==n and same(rows[0]['pose'],[0,0,0]) and same(rows[-1]['after'],TARGET)
    assert all(s['at_goal'] and s['command']==[0,0] and same(s['pose'],TARGET) for s in rows[-2:])
    assert not rows[-3]['at_goal'] or rows[-3]['command']!=[0,0]
    result=stats(rows);check=details['motion']
    for key,actual in [('travel_m','travel_m'),('reverse_m','reverse_m'),('reverse','reverse_steps'),('forward','forward_steps'),('spin','spin_steps'),('abs_deg','abs_deg'),('net_deg','signed_deg'),('stationary','stationary_steps')]:
        assert near(result[key],check[actual])
    counts={s:sum(r['counts'][s] for r in rows) for s in ('requests','maintenance','fresh','maintenance_fresh')}
    for key,value in counts.items():
        assert value==(work['admitted' if key=='requests' else key] if new else m['work'][key])
    exit_v=next(r['v'] for r in rows if body(r['pose'])>3)
    if not new:assert exit_v==m['exits']['body_m']
    for key in ('map_ms','plan_ms'):
        result[key]=fsum(r[key] for r in rows)
        assert near(result[key],v[key]['total'] if new else m[key])
    result.update(whole_out_v=exit_v,last_incoming_prior_v=max(t['v'] for t in rows if t['incoming_prior']),wall_launch_s=wall,
        counts=counts,terminal_v=n+1,first_goal_pose_v=next(t['v'] for t in rows if same(t['pose'],TARGET)),planar_counts=work)
    starts=list(published)
    for start,end in zip(starts,starts[1:]+[n+1]):
        published[start]['realized_through_v']=end-1;published[start]['executed']=stats(rows[start-1:end-1])
    print(k,n,exit_v,result['last_incoming_prior_v'],result['first_goal_pose_v'],counts,[(s,p['executed']['spin']) for s,p in published.items()])
    return dict(summary=result,frames=rows,dispatches=published,source=str(base),trajectory_sha=details['trajectory'],
        wire_sha=details['status_zip_sha256'],term=term)
def main():
    assert __debug__
    old=rd(OLD,'7f60354db2ca772c588dd6b485288c49b5037d51981b9fe54102797e5b16034f')
    h=rd(H/'history.json','1c5feeaaf8f51b9b51f04fced704c413636cf3277351fe468c93d16073f9d0f4')
    term=rd(H/'history_terminal.json','80f0f71de92cdb5b00f9dcac18788cebaeaf7748342e6da310e8b2170df1f22a')
    arms={k:read_arm(k,old,h,term) for k in [*old['arms'],MEAN,PS]}
    first={}
    for i,k in enumerate(arms):
        for z in list(arms)[i+1:]:
            f,g=arms[k]['frames'],arms[z]['frames']
            u={field:next((x['v'] for x,y in zip(f,g) if x[field]!=y[field]),None) for field in ('word','command','pose','ht','odom','cloud')}
            if u['command']:assert u['command']+1==u['pose']==u['ht']==u['odom']==u['cloud']
            first[k+' vs '+z]=u
    two=first[MEAN+' vs '+PS]
    assert two['word']==28 and two['command']==53 and two['pose']==54
    for iv,jv in [(28,28),(142,134)]:
        u=arms[MEAN]['dispatches'][iv];v=arms[PS]['dispatches'][jv]
        assert u['xy']['raw_sha256']==v['xy']['raw_sha256'] and same(u['target'],v['target'])
    assert first['baseline vs repair']['command'] is None
    result=dict(scope='Six observed Tunnel193 runs, original v32 stop condition. No independent controller end latch or six-topic seal. Paired HT and odom via source indices and signed readers, not a new HT replay.',goal=TARGET,arms=arms,first=first,sources=REF)
    fn=OUT/'six.json';fn.write_text(json.dumps(result,separators=(',',':'),allow_nan=False)+'\n');print(digest(fn))
if __name__=='__main__':main()
