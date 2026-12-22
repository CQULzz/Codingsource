"""Build an offline, browser-only player of the closed main Tunnel recording.

No search, service or ROS. Every change is encoded in increasing source order.
Source masks and paths are checked again after decoding the embedded data.
"""
from pathlib import Path
from collections import Counter,defaultdict
from hashlib import sha256
from math import atan2,cos,sin,dist,hypot,remainder,tau,fsum
from base64 import b64encode,b64decode
from zlib import crc32
import json,sys,struct
import numpy as np
from draw import OUT,WS,require
from tunnel_main_run import BASE,REF,TICK,S,H,GOAL,check_sources,read,pin,path,occupancy
from indoor391_map import read_wire
from indoor391_heading_run import Mission
from tunnel120_run import grid,distance
from tunnel193_run import write,within
from garage_hits import CDR,digest
from ingress_wire import CDR as Wire
from door_run import aligned
from sensor_run import command

NAME='tunnel_main_viewer'
HTML=OUT/(NAME+'.html')
ROOT=Path(__file__).resolve().parent
RAW_SUMMARY=OUT/'tunnel_main_01.json'
B=(-300,136,-92,150)
L,R,BOT,TOP=B
W=R-L+1;HEIGHT=TOP-BOT+1
Y,X=np.mgrid[TOP:BOT-1:-1,L:R+1]
PRIOR=(abs(4*X)+2)**2+(abs(4*Y)+2)**2<=300**2
NAMES=['visited_hubs','scanned_undriven','heading_ports','candidate_only','verified_arcs','withdrawn_arcs']


def serialize(obj):return json.dumps(obj,ensure_ascii=False,separators=(',',':'),allow_nan=False)


def hub_layers(raw,ns):
    """Decode the frozen MarkerArray layout, including delete actions and empty trailing arrays."""
    c=Wire(raw)
    require(c.unpack('I')==(6,),'marker count')
    groups={};counts={}
    for i,name in enumerate(NAMES):
        c.header(ns);require(c.string()==name,'marker name')
        ident,kind,action=c.unpack('iii')
        require(ident==0 and kind==(7 if i<2 else 5) and action in (0,2),'marker type')
        require(c.floats(7)==[0.,0.,0.,0.,0.,0.,1.],'marker origin')
        c.floats(3);c.unpack('4fiI');c.unpack('B',1)
        n,=c.unpack('I');counts[name]=n
        require((n==0)==(action==2),'marker empty')
        if n:
            c.i+=-c.i%8
            xyz=np.frombuffer(c.data,dtype='<f8',count=n*3,offset=c.i).reshape(n,3)
            c.i+=n*24
            require(np.isfinite(xyz).all(),'marker coordinates')
            if i<2:
                ij=np.rint(xyz[:,:2]/S).astype(int)
                require(np.max(abs(xyz[:,:2]-ij*S))<1e-8,'registered hubs')
                groups[name]=ij.tolist()
        elif i<2:groups[name]=[]
        # Color array, texture, empty CompressedImage, UV, text, mesh resource and MeshFile.
        require(c.unpack('I')==(0,) and not c.string() and c.unpack('iI')==(0,0)
            and not c.string() and not c.string() and c.unpack('II')==(0,0) and
            not c.string() and not c.string() and not c.string() and c.unpack('I')==(0,)
            and c.unpack('B',1)==(0,),'empty Marker extension')
    c.finish()
    return groups,counts


def change(prev,now):
    # Each reversible run carries its start index, 16-bit length and one byte of XOR.
    diff=(now^prev).ravel()
    edges=np.r_[0,np.flatnonzero(diff[1:]!=diff[:-1])+1,diff.size]
    runs=bytearray()
    for i,j in zip(edges[:-1],edges[1:]):
        if diff[i]:runs.extend(struct.pack('<IHB',int(i),int(j-i),int(diff[i])))
    return b64encode(runs).decode()


def apply_delta(state,encoded):
    for p,n,c in struct.iter_unpack('<IHB',b64decode(encoded,validate=True)):
        require(p+n<=state.size and n>0 and c>0,'delta run')
        state[p:p+n]^=c


def pack_set(body):
    if not body:return ''
    z=sorted((TOP-y)*W+x-L for x,y in body)
    require(z[0]>=0 and z[-1]<W*HEIGHT and len(z)==len(set(z)),'body bounds')
    a=np.array(z);k=np.r_[0,np.flatnonzero(np.diff(a)!=1)+1,len(a)]
    return b64encode(b''.join(struct.pack('<IH',int(a[i]),int(j-i)) for i,j in zip(k[:-1],k[1:]))).decode()


def check_layer(packet,ns,expected):
    (x,y),a=occupancy(packet,ns);h,w=a.shape;u=TOP-y-h+1;j=x-L
    require(u>=0 and j>=0 and u+h<=HEIGHT and j+w<=W,'full occupancy extent')
    canvas=np.full((HEIGHT,W),-1,np.int8);canvas[u:u+h,j:j+w]=a[::-1]
    require(np.array_equal(canvas,expected),'per-cell map v'+str(ns//TICK))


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


def inspect_plan(m,n,p,g,hubs,world,driven,v,ref):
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
    ii=[]
    for u in g:
        ids=[j for j,z in enumerate(p) if aligned(u,z)]
        require(len(ids)==1,'global node mismatch')
        ii.append(ids[0])
    require(ii[0]==0 and ii[-1]==len(p)-1 and all(i<j for i,j in zip(ii,ii[1:])),'global order')
    sites={tuple(q):name for name in NAMES[:2] for q in hubs[name]}
    require(len(sites)==n['sites'] and len(hubs[NAMES[1]])==n['unvisited_sites'],'raw markers')
    ports=[]
    for u in g[1:-1]:
        k=tuple(round(a/S) for a in u[:2]);ports.append([*k,sites.get(k),direct(k),k in driven])
    new={q for q in body if direct(q) and q not in driven}
    if v==131:
        full=ref['full']
        require(ii==[j-1 for j in full['global_at_local']] and sorted(body)==list(map(tuple,full['body'])) and
            sorted(new)==list(map(tuple,full['new'])) and checked==full['readers'] and len(new)==2182,
            'v131 originally audited footprint, route and gates')
    return dict(path=p,globalPath=g,idx=ii,ports=ports,word=n['word'],source=n.get('prefix_source'),prefix=n['intermediate'],
        status=n['status'],atGoal=n['at_final_goal'],connectors=n['connectors'],body=pack_set(body),
        bodyCount=len(body),freshBody=len(new),priorBody=n['swept_prior_cells'],readers=len(readers),
        priorReaders=len(prior),sample=sample,margin=margin,readerSha=sha256(serialize(checked).encode()).hexdigest())


def collect():
    m,official,commit=check_sources()
    require(pin(RAW_SUMMARY)=='c280179568a04bd12ea8017c42ceee4c92d1af20f9e0e335fc004a299062d86a','first independent audit')
    ref=read(RAW_SUMMARY);trace=read(BASE/'sim/trajectory.jsonl');arrivals=read(BASE/'arrival.jsonl')
    require(len(trace)==len(ref['frames'])==237 and len(arrivals)==3074 and ref['installation']==commit and
            Counter(q['topic'] for q in arrivals)==official['topics'],'sealed sample size')
    names=set();by=defaultdict(list)
    for item in arrivals:
        k=item['file'];v=item['version']
        require(k not in names and Path(k).name==k and item['stamp_ns']==TICK*v,'raw frame identity')
        by[v].append(item);names.add(k)
    require(names=={p.name for p in (BASE/'wire').iterdir()} and set(by)==set(range(1,238)),'wire inventory')
    world=Mission();prev=np.zeros_like(X,dtype=np.uint8);frames=[];audit=[];last=None;driven=set()
    mask=np.zeros_like(X,bool);start=None;lastMove=None;metres=reverse=0.;hits=0;allposes=[]
    require(PRIOR.sum()==17393,'fixed 3m prior')
    for v,(t,prior) in enumerate(zip(trace,ref['frames']),1):
        ns=v*TICK;feed=[];data={}
        for r in by[v]:
            raw=(BASE/'wire'/r['file']).read_bytes();name=r['topic']
            require(sha256(raw).hexdigest()==r['sha256'] and r['sha256'] in prior['raw_sha256'][name],
                'capture bytes v'+str(v))
            if name=='execution_status':feed.append(read_wire(raw,name,ns)[0])
            else:
                require(name not in data,'duplicate wire item');data[name]=raw
        od=read_wire(data['odom'],'odom',ns)[0];pose=[*od['xyz'][:2],od['yaw']]
        require(pose==prior['pose'] and aligned(pose,t['odom_xyyaw']) and t['stamp_ns']==ns and
                aligned(pose,[t['x'],t['y'],t['yaw']]) and all(e['sync_nav'] and aligned(e['entity_xyyaw'],pose)
                    for e in feed),'same-stamp entity')
        allposes.append(pose)
        if last:
            src=[e for e in feed if e.get('source_version')==v-1]
            require(len(src)==1 and src[0]['path_stamp_ns']==src[0]['nav_ack_ns']==ns-TICK and
                src[0]['state']==t['state'],'incoming receipt')
            ds=t['signed_m'];da=t['turn_rad']
            require(aligned(m.advance((*last,0),(ds,da)),pose),'measured transition')
            metres+=abs(ds);reverse+=max(0,-ds)
            if abs(ds)>1e-9:lastMove=[v,pose[0]-last[0],pose[1]-last[1],ds]
        a,ctr=grid(data['ht'],ns,pose);world.ingest(a,ctr)
        hit=m.measured_sweep(last,pose);driven.update(hit);last=pose
        ix,iy=zip(*hit);mask[TOP-np.array(iy),np.array(ix)-L]=True
        require(len(driven)==mask.sum(),'measured footprint extent')
        ox=world.o
        def crop(a):
            part=a[ox+L:ox+R+1,ox+BOT:ox+TOP+1].T[::-1]
            require(a.sum()==part.sum(),'complete map coverage')
            return part
        direct=crop(world.direct);veto=crop(world.veto);hard=crop(world.hard);ever=crop(world.me)
        seen=crop(world.seen);un=direct&~mask
        state=direct.astype(np.uint8)+2*veto.astype(np.uint8)+4*mask.astype(np.uint8)+8*PRIOR.astype(np.uint8)
        state+=16*hard.astype(np.uint8)+32*ever.astype(np.uint8)
        require(not (direct&veto).any() and not (hard&~veto).any(),'nonambiguous classes')
        count=dict(direct=int(direct.sum()),undriven=int(un.sum()),driven=len(driven),measured=int(ever.sum()),
            outsideDirect=int((mask&~direct).sum()),veto=int(veto.sum()),hard=int(hard.sum()),
            priorOnly=int((PRIOR&~direct&~veto).sum()),htMe=int(a['me'].sum()))
        delta=change(prev,state);prev=state
        f=dict(v=v,stamp=ns,pose=pose,action=[t['signed_m'],t['turn_rad']],receipt=t['state'],move=lastMove,
            distance=metres,reverse=reverse,clearance=distance(pose,.465,.35)-3,delta=delta,counts=count,
            crc=crc32(state.tobytes()),plan=None,hubs=None)
        if v<237:
            n=read_wire(data['navigation_status'],'navigation_status',ns)[0];next_t=trace[v]
            act=read_wire(data['actions'],'actions',ns)[0]
            p,g,history=[path(data[k],ns) for k in ('path','global_path','trajectory')]
            o=CDR(data['goal'],ns);x,y,z,i,j,k,w=[o.number('d') for _ in range(7)]
            require(i==j==0 and aligned([x,y,2*atan2(k,w)],GOAL) and aligned(n['requested_goal'],GOAL),'fixed goal')
            require(n==next_t['source_status'] and n['ok'] and ns==n['map_ns']==n['plan_ns']==n['stamp_ns']
                  ==next_t['source_plan_ns']==next_t['nav_ack_ns'] and v==n['version']==next_t['source_version']
                  and all(n[k]==val for k,val in act.items()) and n['word']==prior['word'] and
                  p==prior['path'] and g==prior['global_path'] and len(p)==len(n['word'])+1==n['path_poses']
                  and len(history)==v and all(aligned(u,b) for u,b in zip(history,allposes)) and aligned(p[0],pose),
                  'wire plans and history')
            _,ds,da=command(pose,p,1)
            require(dist([ds,da],[next_t['signed_m'],next_t['turn_rad']])<1e-7,'authorized action')
            check_layer(data['observed'],ns,np.where(veto,100,np.where(seen,0,-1)))
            check_layer(data['untraversed'],ns,np.where(un,100,-1))
            require(count['direct']==n['direct'] and count['veto']==n['veto'] and count['measured']==n['measured_cells']
                and count['undriven']==n['untraversed_cells'] and n['observed_cells']==int(seen.sum()) and
                n['prior_cells']==int(PRIOR.sum()) and len(hit)==n['executed_support_cells'] and
                n['executed_prior_cells']==sum(not world.direct[world.ix(pt)] for pt in hit),
                'navigation counts v'+str(v))
            groups,num=hub_layers(data['roadmap'],ns)
            f['hubs']=[groups[z] for z in NAMES[:2]]
            f['plan']=inspect_plan(m,n,p,g,groups,world,driven,v,ref)
            f['plan']['markerCounts']=num
            hits+=1
        else:
            require(set(data)=={'ht','odom'} and t['state']=='reached' and f['plan'] is None,'terminal observation')
        audit.append(dict(v=v,ns=ns,sha=sha256(state.tobytes()).hexdigest(),cell_crc32=f['crc'],counts=count,
            cdr=prior['raw_sha256'],map_source='HT/odom reconstruction without published maps' if v==237 else
                'HT/odom reconstruction, exact observed and untraversed CDR match',
            path_poses=len(f['plan']['path']) if f['plan'] else None,reader_sha256=f['plan']['readerSha'] if f['plan'] else None))
        frames.append(f)
    require(hits==236 and frames[-1]['delta']=='' and frames[-1]['counts']==frames[-2]['counts'] and
        next(f['v'] for f in frames if f['clearance']>0)==111 and abs(metres-official['distance_m'])<1e-7 and
        abs(reverse-official['signed_reverse_m'])<1e-7 and all(f['plan']['atGoal'] for f in frames[233:236]) and
        all(f['action']==[0,0] for f in frames[234:]),'actual arrival and final observation')
    result=dict(schema=1,bounds=B,res=S,commit=commit,goal=GOAL,frames=frames)
    return result,audit


def verify(obj,audit):
    """Reverse through zero as well as forward. Validate packed footprints and global poses."""
    state=np.zeros(W*HEIGHT,np.uint8)
    for reverse in [False,True]:
        for f in obj['frames'][::-1 if reverse else 1]:
            a=audit[f['v']-1]
            if not reverse:apply_delta(state,f['delta'])
            require(sha256(state.tobytes()).hexdigest()==a['sha'] and crc32(state.tobytes())==f['crc'],
                 'seek map identity')
            p=f['plan']
            if not reverse and p:
                pos=np.zeros(W*HEIGHT,bool)
                for k,n in struct.iter_unpack('<IH',b64decode(p['body'],validate=True)):pos[k:k+n]=True
                require(pos.sum()==p['bodyCount'] and np.count_nonzero((state[pos]&5)==1)==p['freshBody']
                   and np.count_nonzero((state[pos]&11)==8)==p['priorBody'] and
                   all(aligned(p['path'][i],u) for i,u in zip(p['idx'],p['globalPath'])),'stored plan and body')
            if reverse:apply_delta(state,f['delta'])
    require(not state.any(),'reverse to empty baseline')


def build():
    data,rows=collect()
    template=ROOT/'tunnel_viewer.html'
    content=template.read_text()
    require(content.count('__TUNNEL_DATA__')==1,'template')
    data_text=serialize(data)
    require('</' not in data_text,'unsafe JSON')
    html=content.replace('__TUNNEL_DATA__',data_text)
    reread=json.loads(html.split('<script id="record" type="application/json">')[1].split('</script>')[0])
    verify(reread,rows)
    require(serialize(reread)==data_text,'payload roundtrip')
    HTML.write_text(html)
    require(HTML.read_text()==html,'local bytes')
    write(OUT/(NAME+'_audit.json'),dict(input=str(BASE),installation=data['commit'],source_sha256=H,
       frames=rows,inventory_cdr=3074,observed_and_undriven_equal=236,markers_and_plans=236,confirmed_intervals=236,
       decoder_roundtrip_frames=237,derived_only_last=237,delta_encoding='XOR runs, unsigned little endian IHB. y decreases first row to last. Bit0 direct, 1 veto, 2 actual sweep, 3 fixed prior, 4 hard, 5 measured union.',
       delta_bounds=B,html_bytes=HTML.stat().st_size,html_sha256=digest(HTML),template_sha256=digest(template),
       generator_sha256=digest(Path(__file__)),embedded_json_sha256=sha256(data_text.encode()).hexdigest()))
    print(NAME,HTML.stat().st_size,digest(HTML),rows[-1]['counts'])


if __name__=='__main__':build()
