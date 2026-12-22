"""Assemble the sealed Indoor Scout arm into a single offline viewer. No planning."""
from pathlib import Path
from collections import Counter
from math import dist,hypot,fsum,remainder,tau
from zipfile import ZipFile
from hashlib import sha256
from zlib import crc32
from base64 import b64encode,b64decode
import json,struct
import numpy as np
from draw import OUT,WS,require
from indoor391_heading_run import Mission,geometry as frozen,route,pin,read,SOURCES
from indoor391_v31b_run import TICK,Ledger,N
from indoor391_map import read_wire
from tunnel120_run import grid,distance,read_cdr
from tunnel_viewer_build import change,apply_delta,serialize
from tunnel193_run import write,within
from door_run import aligned,canonical_sha,digest
from sensor_run import command

ROOT=Path(__file__).resolve().parent
NAME='indoor391_viewer'
B=(-132,453,-180,157);L,R,BOT,TOP=B
W=R-L+1;HEIGHT=TOP-BOT+1
S=.04
Y,X=np.mgrid[TOP:BOT-1:-1,L:R+1]
PRIOR=(abs(4*X)+2)**2+(abs(4*Y)+2)**2<=300**2
V=(1,22,85,196,314)
MODES=['pair_path_ticks','same_lattice','first_translation','refresh']
HTML=OUT/(NAME+'.html')


def curves():
    src=OUT/'indoor391_v31b_four.json'
    require(pin(src)=='3ee50bf6f98f0492278cd34a68c86b1411f70ee0ba7ed5099641daedc8b4d29d','four sealed studies')
    summary=read(src)
    require(summary['initial_identical'] and summary['all_released'] and summary['all_terminal_locked'],'released only')
    out={}
    for mode in MODES:
        p=OUT/f'indoor391_v31b_{mode}.json'
        require(pin(p)==summary['input_sha256'][str(p.relative_to(WS))],mode)
        src=read(p);rows=src['frames'];n=[z['cells'] for z in rows]
        if mode==MODES[0]:arm=src
        q=summary['totals'][mode]
        require(len(rows)==391 and all(f['v']==j+1 and abs(f['t_s']-j/10)<1e-8 for j,f in enumerate(rows)) and
                all(a<=b for a,b in zip(n,n[1:])) and n[-1]==q['final_cells'] and
                sum(a+b for a,b in zip(n,n[1:]))==q['twice_sum'] and q['terminal_approved'] and
                q['wrapper_rc']==int(mode!=MODES[0]),'synchronized curve audit')
        out[mode]=n
    first=summary['mechanism']
    require(first['same_lattice minus refresh']['firsts']['native_geometry']==5 and
        first['first_translation minus refresh']['firsts']['native_geometry']==60,'upstream caveat')
    return arm,out,summary['scout_dispatches']


def menu(m,n,v,prior):
    q=n['exploration_choice'];a=q['route_audit'];orig=a['menu'];ports=orig['ports'];first=orig['first']
    require(canonical_sha(orig)==a['menu_sha256'] and a['budget_ns']==15_000_000_000 and
        q['continuation']=='none' and q['next_goal'] is None and n['successor'] is None and q['eligible'] and
        n['decision_version']==v==prior['v'] and n['target']==prior['goal'] and
        n['continuation_trials']==a['attempted_pairs']==len(orig['proposed'])==prior['tried'] and
        n['verified_continuations']==prior['verified'] and a['verified_in_budget']==prior['in_budget']
        and q['control_ticks']==prior['ticks'] and n['exploration_candidates']==len(first) and
        orig['root']==n['grid_root'] and not a['ingress_ticks'] and len(orig['ingress'])==1,'recorded menu')
    failures={tuple(z['goal']):z['status'] for z in a['failures'] if z['start']==orig['root']}
    options=[];labels={};selected=ports.index(q['goal']);root=orig['root']
    for k,g in enumerate(ports):
        xy=tuple(g[:2]);labels.setdefault(xy,chr(65+len(labels)))
        r=dict(index=k,xy=list(xy),label=labels[xy],heading=g[2],angle=m.T.TH[g[2]],chosen=k==selected)
        eligible=[e for e in first if e[0][:3]==g[:3]]
        require(len(eligible)<=1 and g[3] is None,'one eligible end per nominated orientation')
        if eligible:
            end,word,margin,ticks,gain=eligible[0]
            check=route(m,root,word)
            require(check['ticks']==ticks<=150 and check['end']==end and gain>0 and
                any(i==first.index(eligible[0]) and dest is None and t==ticks and val==gain
                    for i,dest,t,val,_ in a['ordered']),'eligibility, ticks and rank')
            if r['chosen']:
                require(word==n['word'] and first[q['index']]==eligible[0] and q['end']==end and q['gain']==gain
                    and q['control_ticks']==ticks and a['ordered'][0]==[q['index'],None,ticks,gain,None],
                    'selected entry')
            r.update(ticks=ticks,gain=gain,endGear=end[3],status='selected' if k==selected else 'eligible')
        else:
            require(failures[tuple(g)]=='hybrid_budget' and not r['chosen'],'raw first query loss')
            r.update(status='hybrid_budget')
        options.append(r)
    require(len(labels)==4 and len(first)+len(failures)==len(ports) and
            sum(bool(row[1]) for row in a['ordered'])==a['verified_in_budget'],'four XY and continuation ranking')
    return dict(v=v,options=options,first=len(first),goal=n['target'],ticks=q['control_ticks'],gain=q['gain'],
        followTried=prior['tried'],followVerified=prior['verified'],followRanked=prior['in_budget'],
        selected=selected,eligibleIndex=q['index'],sha=a['menu_sha256'])


def pack_set(body):
    if not body:return ''
    z=sorted((TOP-y)*W+x-L for x,y in body)
    require(z[0]>=0 and z[-1]<W*HEIGHT and len(z)==len(set(z)),'body bounds')
    a=np.array(z);k=np.r_[0,np.flatnonzero(np.diff(a)!=1)+1,len(a)]
    return b64encode(b''.join(struct.pack('<IH',int(a[i]),int(j-i)) for i,j in zip(k[:-1],k[1:]))).decode()


def geometry(m,p,word):
    # Reconstruct only actions already serialized on Path. Turns may start between lattice headings.
    body=set();reads=set()
    if not word:return m.measured_sweep(None,p[0]),reads
    for src,dst,op in zip(p,p[1:],word):
        x,y,a=src;i,j=round(x/S),round(y/S)
        h=min(range(16),key=lambda k:abs(remainder(a-m.T.TH[k],tau)))
        u,v,k=m.T.step((i,j,h),op)
        if aligned(src,(i*S,j*S,m.T.TH[h])) and aligned(dst,(u*S,v*S,m.T.TH[k])):
            b,r,_=m.template(h,op)
            body.update((i+dx,j+dy) for dx,dy in b)
            reads.update((i+dx,j+dy,d,z) for dx,dy,d,z in r)
        else:
            cmd=((1 if op=='F' else -1)*dist(src[:2],dst[:2]),0.) if op in 'FR' else (0.,remainder(dst[2]-a,tau))
            require(m.name(cmd)==op and aligned(m.advance((*src,0),cmd),dst),'continuous original action')
            b,r=m.geometry((0.,0.),(*src,0),cmd);body.update(b);reads.update(r)
    require(all(L<=x<=R and BOT<=y<=TOP for x,y in body),'planned footprint')
    return body,reads


def inspect_plan(m,n,p,world,driven,v):
    body,readers=geometry(m,p,n['word'])
    def direct(q):return bool(world.direct[world.ix(q)])
    def support(q):return direct(q) or (within(*q) and not world.veto[world.ix(q)])
    require(len(body)==n['swept_support_cells'] and all(map(support,body)) and
        sum(map(direct,body))==n['swept_measured_cells'] and
        not n['swept_unsupported_cells'] and len(readers)==n['directional_gates'],'planned support v'+str(v))
    checked=[];scored=[];prior=[]
    for key in sorted(readers):
        x,y,d,z=key;pt=x,y;cx,cy=m.centre(key);score=world.val(key)
        require(support(pt) and support((cx,cy)),'unsupported direction reader')
        if score is None:
            require(within(x,y) and within(cx,cy),'missing score outside prior');prior.append(key)
        else:
            require(score>=z/100,'direction threshold');scored.append((score-z/100,key))
        checked.append([*key,score])
    margin=0. if prior else (min(scored)[0] if scored else None)
    require(margin==n['gate_margin'] and len(prior)==n['prior_gates'] and len(scored)==n['scored_gates'],
        'original directional checks v'+str(v))
    sample=None
    if readers:
        key=min(scored)[1] if scored else prior[0];x,y,d,z=key
        values=[world.val((x,y,k,0)) for k in range(8)]
        sample=dict(cell=[x,y],origin=list(m.centre(key)),direction=d,threshold=z,scores=values)
    new={q for q in body if direct(q) and q not in driven}
    return dict(path=p,word=n['word'],status=n['status'],body=pack_set(body),
        bodyCount=len(body),freshBody=len(new),priorBody=n['swept_prior_cells'],readers=len(readers),
        priorReaders=len(prior),sample=sample,margin=margin,readerSha=sha256(serialize(checked).encode()).hexdigest(),
        length=n['path_m'],arrivalDistance=dist(p[0][:2],n['target'][:2]))


def build():
    m=frozen();ref,area,dispatches=curves();arm=Ledger('pair_path_ticks')
    require(str(arm.p)==ref['source'] and all(arm.h(WS/k)==h for k,h in ref['hashes'].items()),'same study')
    world=Mission();prev=np.zeros_like(X,dtype=np.uint8);frames=[];audit=[];last=None;driven=set();menus=[]
    mask=np.zeros_like(X,bool);lastMove=None;metres=reverse=0.;pub=[];active=None;wp=0;selected=None
    require(PRIOR.sum()==17393,'fixed prior')
    with ZipFile(arm.p/'wire.zip') as w,ZipFile(arm.p/'rejection_cdr.zip') as z,ZipFile(arm.p/'consumer_cdr.zip') as c:
        for v,t in enumerate(arm.tr,1):
            ns=TICK*v;pose=t['odom_xyyaw'];b=arm.tr[v] if v<N else arm.term;trace=ref['frames'][v-1]
            pair=arm.cdr['frames'][str(ns)];data={};hashes={}
            require(set(arm.index[v])=={'ht','odom','path','navigation_status','actions','execution_status'},'only archived topics')
            for name,events in arm.index[v].items():
                hashes[name]=[]
                for file,item in sorted(events,key=lambda z:z[1]['seq']):
                    blob=read_cdr(w if file=='wire.zip' else z,item,ns)
                    hashes[name].append(item['sha256'])
                    if name in ('ht','odom'):require(blob==read_cdr(c,pair['/scout/'+name],ns),'dual CDR match')
                    if name=='ht':a,center=grid(blob,ns,pose);world.ingest(a,center)
                    else:
                        q,txt=read_wire(blob,name,ns)
                        if name=='execution_status':pub.append(q)
                        else:
                            require(name not in data,'duplicate');data[name]=q
                            if name=='navigation_status':navText=txt
            n=data['navigation_status'];od=data['odom'];p=[[x,y,a0] for x,y,_,a0 in data['path']]
            require(n==b['source_status']==arm.primary['navigation_status'][ns] and n['version']==v==b['source_version'] and
                n['stamp_ns']==t['stamp_ns']==n['map_ns']==n['plan_ns']==ns==b['nav_ack_ns']==b['source_plan_ns'] and
                pose==trace['pose'] and aligned(pose,[*od['xyz'][:2],od['yaw']]) and
                aligned(pose,[t['x'],t['y'],t['yaw']]) and aligned(pose,n['measured_pose']) and n['ok'] and
                data['actions']=={k:n[k] for k in ('stamp_ns','plan_ns','version','ok','word')} and
                p and len(p)==n['path_poses']==len(n['word'])+1 and aligned(p[0],pose) and aligned(p[-1],n['target']) and
                abs(fsum(dist(x[:2],y[:2]) for x,y in zip(p,p[1:]))-n['path_m'])<5.1e-6,'original Path and feedback')
            if v<N:
                if p!=active or t['state']!='tracking':wp=int(len(p)>1)
                active=p;wp,ds,da=command(pose,p,wp)
                require(dist([ds,da],[b['signed_m'],b['turn_rad']])<1e-7 and
                    aligned(m.advance((*pose,0),(ds,da)),b['odom_xyyaw']),'authorized action')
            else:
                require(not b['motion_issued'] and b['locked'] and b['source_status_raw']==navText and
                        b['path_poses']==len(p)==39 and aligned(pose,b['entity_xyyaw']) and
                        t['state']=='tracking','terminal plan without another action')
            if v in V:
                require(n['status']=='verified' and (v==1 or (t['state']=='reached' and
                    aligned(pose,menus[-1]['goal']) and v-menus[-1]['v']==menus[-1]['ticks'])),'reached then selected')
                menus.append(menu(m,n,v,dispatches[len(menus)]));selected=n['exploration_choice']
            else:require(n['status']=='revalidated' and t['state']=='tracking','on the way')
            require(n['exploration_choice']==selected and n['decision_version']==menus[-1]['v'] and
                    n['target']==menus[-1]['goal'] and n['successor'] is None,'preserved selection')
            if last:
                ds=t['signed_m'];da=t['turn_rad'];metres+=abs(ds);reverse+=max(0,-ds)
                if abs(ds)>1e-9:lastMove=[v,pose[0]-last[0],pose[1]-last[1],ds]
            hit=m.measured_sweep(last,pose);driven.update(hit);last=pose
            ix,iy=zip(*hit);mask[TOP-np.array(iy),np.array(ix)-L]=True
            require(len(driven)==mask.sum(),'actual envelope')
            ox=world.o
            def crop(src):
                part=src[ox+L:ox+R+1,ox+BOT:ox+TOP+1].T[::-1]
                require(src.sum()==part.sum(),'full HT extent')
                return part
            direct=crop(world.direct);veto=crop(world.veto);hard=crop(world.hard);ever=crop(world.me)
            state=direct.astype(np.uint8)+2*veto.astype(np.uint8)+4*mask.astype(np.uint8)+8*PRIOR.astype(np.uint8)
            state+=16*hard.astype(np.uint8)+32*ever.astype(np.uint8)
            count=dict(direct=int(direct.sum()),undriven=int((direct&~mask).sum()),driven=len(driven),
                measured=int(ever.sum()),outsideDirect=int((mask&~direct).sum()),veto=int(veto.sum()),
                hard=int(hard.sum()),priorOnly=int((PRIOR&~direct&~veto).sum()),htMe=int(a['me'].sum()),
                actualPrior=n['executed_prior_cells'])
            require(count['direct']==n['direct'] and count['veto']==n['veto'] and
                count['measured']==n['measured_cells']==area[MODES[0]][v-1] and
                count['undriven']==n['untraversed_cells'] and n['observed_cells']==int(world.seen.sum()) and
                n['prior_cells']==17393 and len(hit)==n['executed_support_cells'] and
                n['executed_prior_cells']==sum(not world.direct[world.ix(pt)] for pt in hit) and
                not n['executed_unsupported_cells'] and not n['executed_hard_cells'],'navigation counts v'+str(v))
            plan=inspect_plan(m,n,p,world,driven,v)
            f=dict(v=v,stamp=ns,pose=pose,action=[t['signed_m'],t['turn_rad']],receipt=t['state'],move=lastMove,
                distance=metres,reverse=reverse,clearance=distance(pose,.465,.35)-3,delta=change(prev,state),counts=count,
                crc=crc32(state.tobytes()),plan=plan,menu=len(menus)-1,terminal=v==N)
            prev=state;frames.append(f)
            audit.append(dict(v=v,ns=ns,sha=sha256(state.tobytes()).hexdigest(),cell_crc32=f['crc'],counts=count,
                cdr=hashes,source_decision=n['decision_version'],source_menu_sha256=menus[-1]['sha'],
                path_poses=len(p),reader_sha256=plan['readerSha'],outgoing_issued=v<N))
    require(pub==arm.fb and len(pub)==785 and [z['v'] for z in menus]==list(V) and
        [z['first'] for z in menus]==[8,4,5,4,6] and [z['selected'] for z in menus]==[0,0,2,0,4] and
        [z['followRanked'] for z in menus]==[0,4,2,1,0] and
        next(f['v'] for f in frames if f['clearance']>0)==103 and
        [max(f['v'] for f in frames if f['plan'][k]) for k in ['priorReaders','priorBody']]==[12,33] and
        max(f['v'] for f in frames if f['counts']['actualPrior'])==34 and
        abs(metres-ref['metrics']['distance_m'])<1e-7 and abs(reverse-ref['metrics']['reverse_m'])<1e-7,
        'original sealed arm facts')
    data=dict(schema=1,bounds=B,res=S,frames=frames,menus=menus,area=area)
    pack(data,audit,arm)


def pack(data,audit,arm):
    template=ROOT/'indoor_viewer.html';extra=ROOT/'indoor_viewer_explore.js'
    content=template.read_text().replace('__INDOOR_JS__',extra.read_text())
    require(content.count('__INDOOR_DATA__')==1,'template')
    data_text=serialize(data)
    require('</' not in data_text,'unsafe JSON')
    html=content.replace('__INDOOR_DATA__',data_text)
    reread=json.loads(html.split('<script id="record" type="application/json">')[1].split('</script>')[0])
    require(serialize(reread)==data_text,'lossless embedding')
    state=np.zeros(W*HEIGHT,np.uint8)
    for reverse in [False,True]:
        for f in reread['frames'][::-1 if reverse else 1]:
            a=audit[f['v']-1]
            if not reverse:apply_delta(state,f['delta'])
            require(sha256(state.tobytes()).hexdigest()==a['sha'] and crc32(state.tobytes())==f['crc'],
                 'seek map identity')
            if not reverse:
                p=f['plan'];pos=np.zeros(W*HEIGHT,bool)
                for k,n in struct.iter_unpack('<IH',b64decode(p['body'],validate=True)):pos[k:k+n]=True
                require(pos.sum()==p['bodyCount'] and np.count_nonzero((state[pos]&5)==1)==p['freshBody']
                   and np.count_nonzero((state[pos]&11)==8)==p['priorBody'],'stored plan and body')
            if reverse:apply_delta(state,f['delta'])
    require(not state.any(),'reverse to empty baseline')
    HTML.write_text(html)
    require(HTML.read_text()==html,'local bytes')
    write(OUT/(NAME+'_audit.json'),dict(input=str(arm.p),source_sha256={**arm.hashes,**SOURCES},
       frames=audit,menus=data['menus'],signed_incoming=390,observations=391,terminal_no_action=True,
       decoder_roundtrip_frames=391,map_source='Raw HT and entity trace. No archived global_path, roadmap or occupancy publication.',
       delta_encoding='XOR runs, unsigned little endian IHB. y decreases first row to last. Bit0 direct, 1 veto, 2 actual sweep, 3 fixed prior, 4 hard, 5 measured union.',
       delta_bounds=B,html_bytes=HTML.stat().st_size,html_sha256=digest(HTML),template_sha256=digest(template),ui_sha256=digest(extra),
       generator_sha256=digest(Path(__file__)),embedded_json_sha256=sha256(data_text.encode()).hexdigest()))
    print(NAME,HTML.stat().st_size,digest(HTML),audit[-1]['counts'])


if __name__=='__main__':build()
