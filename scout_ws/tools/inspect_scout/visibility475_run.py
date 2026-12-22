"""Rebuild the old interrupted v475 map only. No ROS, planner, future sensor input or live trials."""
from collections import Counter
from hashlib import sha256
from itertools import islice
from math import ceil,cos,sin,tau,hypot
from zipfile import ZipFile
import json
import numpy as np
from draw import WS,OUT,require
from door_run import aligned,digest
from indoor391_map import read_wire
from tunnel120_run import ROOT,POLICIES,TICK,read_cdr,grid,geometry,canonical,rows
from tunnel120_sites import check_route,rays,visibility
from tunnel193_run import hashfile,HASHES,load,write,within

NAME='tunnel475_visibility'
P=ROOT/POLICIES[0]
E=WS/'evidence/exploration';LOCAL=E/'local_visibility475';R=E/'relay_v1'
N=475;S=.04;LOW=(-530,-310);SHAPE=(820,620)
INT='b2e82e31eadae8977b8935a68b70dc314af1c6575c4402d7c391b85cc66df3fa'


def read_cut():
    old=load(E/'tunnel120_v31a/interrupted.json');current=load(LOCAL/'current.json');other=load(LOCAL/'independent.json')
    snaps=load(R/'snapshots.json')['cases'][0];trace=load(R/'trace.json')
    require(hashfile(E/'tunnel120_v31a/interrupted.json')==INT and old['folder']==str(P)
        and not old['primary_eligible'] and old['integral_m2_s'] is None and old['stall']['first_refusal_source']==N
        and current['version']==other['version']==trace['fork_version']==N and not trace['future_observations_used']
        and not other['future_used'] and not current['roadmap_queries'] and trace['post_fork_outcome'] is None,'old run')
    # Hash the closed containers for provenance. Decode observations only through v475.
    for name in ('consumer_cdr','rejection_cdr','wire'):
        for ext in ('.json','.zip'):
            k=name+ext;require(hashfile(P/k)==old['files'][k],'archive '+k)
    require(all(hashfile(P/k)==old['files'][k] for k in ('feedback/trajectory.jsonl','planning_order.jsonl')),'ledger')
    track=list(islice(rows(P/'feedback/trajectory.jsonl'),N));prev='0'*64;joined=[];count=0
    for i,q in enumerate(rows(P/'planning_order.jsonl'),1):
        h=q.pop('sha256');require(q['seq']==i and q['prev']==prev and canonical(q)==h,'chain');prev=h
        if q['kind']=='join':
            require(q['ns']==(len(joined)+1)*TICK and count==len(joined),'join order');joined.append(q['hashes'])
        elif q['kind']=='issued':
            count+=1;require(count==len(joined)==q['version'],'issue order')
            if count==N:break
    s=q['study'];menu=s['denied_menu'];inv=snaps['inventory']
    require(count==N and prev==current['source_journal_sha256']==trace['journal_sha256'] and
            current['evidence_sha256']==other['evidence_sha256']==s['evidence_sha256']==inv['evidence_sha256']==trace['current_evidence']
            and current['menu_sha256']==trace['original_menu']==inv['menu_sha256']==s['menu_sha256']==canonical(menu)
            and s['causes']==['no_positive_gain_within_budget'] and not s['ok'] and menu['budget_ns']==15_000_000_000
            and menu['root']==current['root']==[-240,-24,12,0] and not menu['bootstrap'] and not current['ingress_ticks']
            and trace['original_step']==[0.,0.] and trace['proposed_step']==[0.,-.12],'v475 identity')
    meta=load(P/'wire.json')
    out={}
    with ZipFile(P/'wire.zip') as z:
        for row in meta['messages']:
            key=row['topic'].split('/')[-1]
            if row['stamp_ns']!=N*TICK or key not in ('path','navigation_status','actions'):continue
            require(key not in out,'duplicate');out[key]=read_wire(read_cdr(z,row,N*TICK),key,N*TICK)[0]
    nav=out['navigation_status']
    require(q['stable_sha256']==canonical({k:z for k,z in nav.items() if k not in ('planner_ms','map_ms')})
        and nav['grid_root']==menu['root'] and not nav['ok'] and not out['path'] and not out['actions']['ok']
        and not out['actions']['word'] and nav['status']=='no_verified_service' and track[-1]['state']=='reached','denial')
    world={k:np.zeros(SHAPE,dtype=bool) for k in ('direct','veto','hard','seen')}
    world['scores']=np.full(SHAPE+(8,),np.nan,dtype=np.float32)
    world['minimum']=np.ones(SHAPE+(8,),dtype=np.float32)
    a,b=[load(P/(k+'.json'))['frames'] for k in ('rejection_cdr','consumer_cdr')]
    with ZipFile(P/'rejection_cdr.zip') as obs,ZipFile(P/'consumer_cdr.zip') as logged:
        for v,(t,hashes) in enumerate(zip(track,joined,strict=True),1):
            ns=v*TICK;pose=t['odom_xyyaw'];r=track[v]['source_status'] if v<N else nav
            require(ns==t['stamp_ns']==r['stamp_ns'] and v==r['version'] and aligned(pose,r['measured_pose'])
                and aligned(pose,[t['x'],t['y'],t['yaw']]),'pose')
            for k in ('odom','ht'):
                topic='/scout/'+k;aa=a[str(ns)][topic];bb=b[str(ns)][topic]
                raw=read_cdr(obs,aa,ns);require(raw==read_cdr(logged,bb,ns) and aa['sha256']==hashes[k],'original pair')
                if k=='odom':
                    od=read_wire(raw,'odom',ns)[0];require(aligned([*od['xyz'][:2],od['yaw']],pose),'raw odometry')
                else:page,(cx,cy)=grid(raw,ns,pose)
            sl=np.s_[cx-LOW[0]-120:cx-LOW[0]+121,cy-LOW[1]-120:cy-LOW[1]+121]
            require(world['direct'][sl].shape==(241,241),'map bounds')
            world['seen'][sl]|=page['me'];world['hard'][sl]|=page['hard']
            world['veto'][sl]&=~page['fresh'];world['veto'][sl]|=page['ob']|world['hard'][sl]
            world['direct'][sl]=page['me']&~world['veto'][sl]
            for k in range(8):
                key=sl+(k,);z=page['s'+str(k)];world['scores'][key]=z
                np.fmin(world['minimum'][key],z,out=world['minimum'][key])
            require(all(int(np.count_nonzero(world[k]))==r['measured_cells' if k=='seen' else k]
                        for k in ('direct','seen','veto')),'terrain v'+str(v))
    return world,current,other,menu,snaps,trace,[q['odom_xyyaw'] for q in track],old['stall']


def domain(world,current,other):
    from scout_navigation import lattice as T
    from scout_navigation.motion import template
    from scipy.ndimage import binary_dilation
    O=current['root'];dx,dy=O[:2]
    R=current['budget']-current['acknowledgement']-current['ingress_ticks']
    require(R==149 and current['bridge']['word']=='' and current['acknowledgement']==1,'net budget')
    disk=sorted((x,y) for x in range(-9,10) for y in range(-9,10) if 16*(x*x+y*y)<=37**2)
    cross=sorted((x,y) for x in range(-8,9) for y in range(-8,9) if x*y==0)
    require(canonical(disk)==current['disk_sha256'] and len(disk)==277 and len(cross)==33,'body masks')
    table=[]
    for k in range(16):
        for c in 'FR+-':
            d,w=T.signed(k,c);x,y,_=T.step((0,0,k),c);n=ceil(max(abs(d)/.06,abs(w)/.12)-1.e-9)
            phases=[(0,0)]
            for j in range(1,n+1):
                f=min(j*.06/abs(d),1.) if d else 0.
                phases.append((round(f*x),round(f*y)))
            body=set(template(k,c)[0])
            require(all((u+i,v+j) in body for u,v in phases for i,j in disk) and
                   all(max(abs(x1-x2),abs(y1-y2))<=1 for (x1,y1),(x2,y2) in zip(phases,phases[1:])),'relaxation')
            table.append([k,c,n,phases])
    require(canonical(table)==current['primitive_table_sha256'],'primitive certificate')
    X,Y=np.ogrid[LOW[0]:LOW[0]+SHAPE[0],LOW[1]:LOW[1]+SHAPE[1]]
    support=world['direct']|(within(X,Y)&~world['veto'])
    def sl(x=0,y=0):
        i=dx-LOW[0]+x;j=dy-LOW[1]+y
        return np.s_[i-R:i+R+1,j-R:j+R+1]
    def erosion(mask):
        z=np.ones((2*R+1,)*2,dtype=bool)
        for x,y in mask:z&=support[sl(x,y)]
        return z
    allowed=erosion(disk);loose=erosion(cross)
    visit=np.zeros_like(allowed);visit[R,R]=True
    step=np.full(visit.shape,-1,dtype=np.int16);step[R,R]=0
    for n in range(1,R+1):
        grown=binary_dilation(visit,structure=np.ones((3,3),bool))&allowed
        step[grown&~visit]=n;visit=grown
    xy=np.argwhere(visit)+[dx-R,dy-R]
    entries=sorted(zip(map(tuple,xy.tolist()),step[visit].tolist()))
    nodes=[q for q,n in entries if n];ref=current['flood']
    require(not np.any(visit&~loose) and int(allowed.sum())==ref['necessary_disk'] and len(nodes)==current['ray_source_count']
        and canonical(entries)==ref['support_sha256'] and canonical(nodes)==current['ray_source_sha256']
        and len(entries)==ref['relaxed_connected'] and int(loose.sum())==other['sources']
        and not np.any(loose&~world['direct'][sl()]),'origin set equality')
    world['domain']=np.zeros_like(support);world['domain'][sl()]=visit
    world['loose']=np.zeros_like(support);world['loose'][sl()]=loose
    return nodes,[(x+dx-R,y+dy-R) for x,y in np.argwhere(loose).tolist()],entries


def cast(world,nodes,radius=60):
    # Separate simultaneous corner side cells before accumulating the first missing event.
    # 0 unknown, 1 direct, 2 inactive seen, 3 veto. Veto takes precedence within each group.
    state=np.select([world['veto'],world['direct'],world['seen']|world['hard']],[3,1,2],default=0).astype(np.uint8)
    if radius==60:
        fan=rays()
    else:
        require(radius==120,'unregistered sensitivity')
        # Extend exactly the same 96 directions, testing both crossed side cells before the diagonal.
        fan=[]
        for k in range(96):
            vx,vy=cos(tau*k/96),sin(tau*k/96)
            ix,iy=(1 if vx>0 else -1),(1 if vy>0 else -1)
            sx,sy=[1/abs(q) if abs(q)>1.e-12 else float('inf') for q in (vx,vy)]
            tx,ty=sx/2,sy/2;x=y=0;ray=[]
            while min(tx,ty)<=radius:
                if abs(tx-ty)<1.e-9:
                    ray.append(((x+ix,y),(x,y+iy)));x+=ix;y+=iy;tx+=sx;ty+=sy
                elif tx<ty:x+=ix;tx+=sx
                else:y+=iy;ty+=sy
                ray.append(((x,y),(x,y)))
            fan.append(ray)
    groups=np.asarray(nodes,dtype=np.int32)-LOW
    require((groups.min(0)>=radius).all() and (groups.max(0)+radius<SHAPE).all(),'ray margin')
    # Per-ray lookup in compact integer indices. Stop each live source at its first boundary.
    linear=state.ravel();base=groups[:,0]*SHAPE[1]+groups[:,1]
    results=np.empty((len(nodes),96),np.int8);results.fill(1)
    for i,ray in enumerate(fan):
        active=np.arange(len(nodes),dtype=np.int32)
        for (x,y),(u,v) in ray:
            if not len(active):break
            start=base[active];a=linear[start+x*SHAPE[1]+y]
            if x!=u or y!=v:
                b=linear[start+u*SHAPE[1]+v]
                a=np.where((a==3)|(b==3),3,np.minimum(a,b))
            stopped=a!=1
            results[active[stopped],i]=a[stopped]
            active=active[~stopped]
    return results,state,fan


def fan_detail(state,fan,xy):
    detail=[]
    for k,ray in enumerate(fan):
        for pair in ray:
            group=sorted(set((int(i+xy[0]),int(j+xy[1])) for i,j in pair))
            flags=[int(state[x-LOW[0],y-LOW[1]]) for x,y in group]
            if any(f!=1 for f in flags):break
        flag=3 if 3 in flags else min(flags)
        hit=[q for q,f in zip(group,flags) if f==flag]
        detail.append(dict(k=k,code=flag,cells=hit))
    return detail


def route_info(world,menu,snaps,trace):
    from scout_navigation.lattice import next_state,signed
    from scout_navigation.motion import template
    relay=trace['proposed_nav']['relay'];root=tuple(menu['root']);j=snaps['selected']
    require(j==1 and all(relay[k]==v for k,v in snaps['book']['rows'][j].items()) and
            menu['first'][j][1]==relay['head']+relay['tail'],'route identity')
    both=[check_route(world,LOW,root,x,y) for x,y in zip(menu['first'],snaps['inventory']['first'],strict=True)]
    require(len(both)==2 and both[0][1]==both[1][1] and
            both[0][0]['center_xy_m']==both[1][0]['center_xy_m'],'shared XY')
    state=root;controls=[];step=0;points=[]
    for name,ref in (('head',snaps['head']),('tail',snaps['tail'])):
        track=[];motions=Counter()
        for c in relay[name]:
            end=next_state(state,c);d,w=signed(state[2],c)
            n=ceil(max(abs(d)/.06,abs(w)/.12)-1e-9)
            if d:track.append(end[:2])
            for i in range(1,n+1):
                frac=min(i*.06/abs(d),1.) if d else 0.
                cell=tuple(round(state[k]+frac*(end[k]-state[k])) for k in (0,1))
                step+=1;motions['translations' if d else 'pivots']+=1
                controls.append(dict(tick=step,cell=cell,leg=name,mode=c,view=bool(d)))
                if d:points.append(cell)
            state=end
        require(canonical(track)==relay['prefix_xy_sha256' if name=='head' else 'tail_xy_sha256'] and
            list(state)==ref['end'] and motions['translations']==ref['translations'] and motions['pivots']==ref['pivots']
            and 1+sum(motions.values())==ref['ticks'],'leg split')
        if name=='head':
            x,y,h,_=state
            _,gates,cells=template(h,'S')
            require(all(world['direct'][x+i-LOW[0],y+j-LOW[1]] for i,j in cells) and
               all(world['scores'][x+i-LOW[0],y+j-LOW[1],k]>=z/100 for i,j,k,z in gates),'cut stop')
    require(set(points)==both[j][1] and step+1==relay['whole_ticks']==335,'sampled controls')
    views=visibility(world,LOW,points);gain=set();first=None
    for ctl in controls:
        if ctl['view']:
            new=views[ctl['cell']];gain.update(new)
            if new and first is None:first=ctl.copy()
        ctl['union']=len(gain)
    remote=sorted(views[state[:2]])
    require(canonical(sorted(gain))==relay['path_set_sha256'] and len(gain)==41 and
        [list(z) for z in remote]==relay['remote_predicted_cells'] and len(remote)==15 and
        controls[148]['union']==0 and controls[148]['cell']==tuple(relay['end'][:2]),'exact predicted cells')
    return dict(candidates=[x[0] for x in both],selected=j,head=snaps['head'],tail=snaps['tail'],
        controls=controls,first_gain=first,predicted=sorted(gain),remote=remote,
        inventory=snaps['inventory'],original_step=trace['original_step'],proposed_step=trace['proposed_step'])


def sensitivity(world,state,large):
    # Any new cell seen by this rule must share a side with a direct predecessor.
    # At a vertex the two side cells form a group. The diagonal can be reached only if both were direct.
    from scipy.ndimage import binary_dilation
    frontier=(state==0)&binary_dilation(world['direct'],structure=np.array([[0,1,0],[1,1,1],[0,1,0]],bool))
    front=np.argwhere(frontier)+LOW
    area=np.argwhere(world['domain'])+LOW
    require(not (world['domain']&~world['direct']).any() and
          not (world['direct'][[0,-1],:].any() or world['direct'][:,[0,-1]].any()),'origin support or bounds')
    # Cheap, exact integer lower bound along +x, with a same-row equality witness.
    gap=int(front[:,0].min()-area[:,0].max())
    witnesses=[(int(x-gap),int(y),int(x)) for x,y in front if x==front[:,0].min() and
               world['domain'][x-gap-LOW[0],y-LOW[1]]]
    require(gap==201 and witnesses==[(-91,-39,110)],'nearest boundary changed')
    i,j,k=witnesses[0];direct_predecessors=[(k+u,j+v) for u,v in [(1,0),(0,1),(-1,0),(0,-1)]
                        if world['direct'][k+u-LOW[0],j+v-LOW[1]]]
    require(direct_predecessors and gap-.5>120,'insufficient range argument')
    mask=np.array([world['domain'][x-LOW[0],y-LOW[1]] for x,y in large],bool)
    require(int(mask.sum())==len(area),'domain coverage')
    extended,_,_=cast(world,[q for q,f in zip(large,mask) if f],120)
    counts=np.bincount(extended.ravel(),minlength=4)
    require(not counts[0] and not counts[2] and int(counts.sum())==len(area)*96,'extended hits')
    return dict(scope='Post hoc only. Include root. The 120-cell proxy extension is not sensor range.',
       frontier_count=len(front),frontier=front.tolist(),region_count=len(area),source=[i,j],first_unknown=[k,j],
       adjacent_direct=direct_predecessors,cell_center_distance=gap,cell_center_distance_m=gap*S,
       nearest_closed_boundary_cells=gap-.5,nearest_closed_boundary_m=(gap-.5)*S,
       rightmost_source_x=int(area[:,0].max()),leftmost_frontier_x=int(front[:,0].min()),
       extended_96x120=dict(rays=extended.size,unknown=int(counts[0]),direct=int(counts[1]),inactive=int(counts[2]),veto=int(counts[3])))


def run():
    geometry()
    world,current,other,menu,snaps,trace,poses,stall=read_cut()
    node,large,entries=domain(world,current,other)
    route=route_info(world,menu,snaps,trace)
    print('first gain',route['first_gain'],'cut',route['controls'][148],'predicted',route['predicted'],flush=True)
    results,state,fan=cast(world,large)
    small=set(node)
    def count(a):
        n=np.bincount(a.ravel(),minlength=4)
        return dict(sources=len(a),rays=a.size,unknown=int(n[0]),direct=int(n[1]),inactive=int(n[2]),veto=int(n[3]))
    wide=count(results);narrow=count(results[[q in small for q in large]])
    require(wide['rays']==other['rays'] and wide['veto']==other['blocked_by_veto'] and wide['direct']==other['fully_direct']
        and wide['inactive']==other['blocked_by_inactive_seen'] and wide['unknown']==narrow['unknown']==0
        and narrow['sources']==current['ray_source_count'],'independent all rays')
    root=tuple(menu['root'][:2]);far=tuple(route['head']['end'][:2]);end=tuple(route['tail']['end'][:2])
    examples={}
    for name,q in [('root',root),('cut',far),('remote',end)]:
        rays0=fan_detail(state,fan,q);hits=sorted(set(x for z in rays0 if z['code']==0 for x in z['cells']))
        require(hits==(route['remote'] if name=='remote' else []),'example trace')
        examples[name]=dict(xy=q,rays=rays0,counts=Counter(z['code'] for z in rays0))
    z=np.select([world['domain'],world['loose'],state==3,state==1,state==2],[4,5,3,1,2],default=0)
    ix,iy=np.nonzero(z);l,r,b,t=map(int,(ix.min(),ix.max(),iy.min(),iy.max()))
    chart=dict(bounds=[l+LOW[0],r+LOW[0],b+LOW[1],t+LOW[1]],
        rows=[''.join(map(str,row)) for row in z[l:r+1,b:t+1].T[::-1].astype(np.uint8)])
    print('plane',chart['bounds'],'narrow',narrow,'wide',wide,'fans',[a['counts'] for a in examples.values()],flush=True)
    extra=sensitivity(world,state,large)
    print({k:v for k,v in extra.items() if k!='frontier'},flush=True)
    d=dict(sensitivity=extra,case=NAME,source=str(P),source_sha256=HASHES,through=N,origin=poses[0],poses=poses,
        scope='Only the interrupted rate_path_ticks history. Decode sensor payloads and order through v475. '
        'Later status totals are cited separately from the closed truncation report. No roadmap query, dispatch, '
        'future sensor input, scene model or inference about actual post-relay gains. Cell grid is 0.04 m.',
        journal=current['source_journal_sha256'],evidence=current['evidence_sha256'],menu=current['menu_sha256'],
        chart=chart,codes=['unknown','direct','seen inactive','veto','relaxed incl root','looser cross only'],
        disk=current['flood'],disk_rays=narrow,cross_rays=wide,examples=examples,route=route,
        exact_support_hash=canonical(entries),legacy_outcome=stall)
    write(OUT/(NAME+'.json'),d);return d


if __name__=='__main__':run()
