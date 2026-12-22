"""Integrity and geometric consistency checks, including independent 3D SAT certificates."""
from run import *
from accept import WS
from collections import defaultdict
import importlib.util
def blocks():
    spec=json.loads((E/'geometry.json').read_bytes())
    need(spec['input_sha256']==QSHA and spec['summary_sha256']==SSHA,'wrong query')
    for path,h in spec['src'].items():need(digest(HERE/path)==h,'source drift')
    for name,h in sorted(spec['blocks'].items()):
        path=E/'blocks'/name;need(digest(path)==h,'output drift')
        with gzip.open(path) as f:
            for line in f:
                n,i,j,k,report=json.loads(line)
                yield (n,i,j,k),report
def stable(c):return 1 if c in (1,2) else c
def joinstates(a):
    s=a['s'];f=a['f'];w=max(s[3:7]);floor=max(f)
    return dict(base=s[0],wheel=w,body=s[1],pad=s[2],support=floor,void=max(a['g']),contact=max(s[7:11]),
                solids=max(w,s[0]),solids_support=max(s[0],w,floor),body_support=max(s[1],floor),pad_support=max(s[2],floor))
def verdict(a,b):
    return ('blocked_at_start' if a==3 else 'uncertain_start' if a else
            'new_block' if b==3 else 'uncertain_sweep' if b else 'clear')
def cross(results):
    cnt=Counter();exceptions=[]
    for (n,i,j,k),stages in results.items():
        start,full,end=stages
        for stage in stages:
            s=stage['s'];f=stage['f'];g=stage['g'];p=stage['p']
            need(all(len(x)==4 for x in (f,g,p)) and len(s)==11,'incomplete')
            need(s==[max((pair[1] for pair in stage['h'].get(str(j),[])),default=0) for j in range(11)],'face witness')
            need(stable(s[2])>=stable(s[1])>=max(stable(v) for v in [s[0],*s[3:7]]),'shape nesting')
            need(all(a>=b for a,b in zip(f,g)),'gap nesting')
            if p[0] or p[1]:
                cnt['ground_samples_bad_stages']+=1
                if max(f)==0:exceptions.append([n,i,j,k,'bad sampled height in covered strip',p])
            if max(f)==3 and not(p[0] or p[1]):cnt['strip_only_flags']+=1
            cnt['support_and_solid_stages']+=1
        for code in ('s','f','g'):
            for pos,(x,y,z) in enumerate(zip(*(a[code] for a in stages),strict=True)):
                need(stable(y)>=max(stable(x),stable(z)),('interval monotonicity',n,i,j,k,code,pos,x,y,z))
                if code=='s' and pos<3:
                    need(y==max(x,z),'short sweep union')
                    left,right,both=[dict(r['h'].get(str(pos),[])) for r in (start,end,full)]
                    need({u:max(left.get(u,0),right.get(u,0)) for u in set(left)|set(right)}==both,'per-face box union')
                    cnt['exact_union_box_checks']+=1
        if k<4:
            rev=results[n,i,j,k+4][0];perm=[0,1,2,6,5,4,3,10,9,8,7]
            for code in ('s','f','g'):
                use=perm if code=='s' else [3,2,1,0]
                actual=start[code];other=[rev[code][j] for j in use]
                if actual!=other:cnt['flip_near_code_difference']+=1
                if list(map(stable,actual))!=list(map(stable,other)):exceptions.append([n,i,j,k,code,actual,other])
            cnt['flipped_starts']+=1
    return dict(counts=cnt,exceptions=exceptions)
def sat(results,used):
    # Only the already-registered CPU geometry module. Direct SAT against 3D
    # triangles is independent of the primary clip-based box implementation.
    mod=importlib.util.spec_from_file_location('geometry_check',WS/'src/scout_sim/scripts/check_sweep.py')
    ref=importlib.util.module_from_spec(mod);mod.loader.exec_module(ref)
    count=Counter();exceptions=[]
    for scene in Z:
        sites=sorted(set((u[1],u[2]) for u in results if u[0]==scene))
        mesh=Scene(scene,np.array(sites)*.04)
        try:
            for h,(dx,dy) in enumerate(D):
                ds=hypot(dx,dy)*.04
                rot=np.array([[dx,-dy],[dy,dx]])/hypot(dx,dy)
                inputs=[];indices=[]
                for j,(cx,cy) in enumerate(sites):
                    f,t,_=mesh.local(cx,cy)
                    mask=(t[:,:,2].max(1)>=.005-EPS)&(t[:,:,2].min(1)<=1.+EPS)
                    t=t[mask];t[:,:,:2]=t[:,:,:2]@rot
                    inputs.extend(t);indices.extend([j]*len(t))
                a=np.array(inputs).reshape(-1,3,3);idx=np.array(indices,dtype=int)
                count['local_obstacle_triangles_across_poses']+=len(a)
                # Atlas of faces at the wheel axle plane, for an independent
                # sufficient collision witness using an inscribed rectangle.
                lines=[];li=[]
                for num,y in enumerate(a):
                    edge=[]
                    for j,b in enumerate(y):
                        v=y[j-1]
                        if (v[2]>R)!=(b[2]>R):
                            edge.append(v[:2]+(b[:2]-v[:2])*((R-v[2])/(b[2]-v[2])))
                    if len(edge)==2:
                        lines.append(edge);li.append(idx[num])
                lines=np.array(lines).reshape(-1,2,2);li=np.asarray(li,dtype=int)
                for z,(l,r) in enumerate(((0.,0.),(0.,ds),(ds,ds))):
                    original=np.asarray([results[scene,x,y,h][z]['s'] for x,y in sites])
                    for pid,(u,w,low,high) in enumerate(BOXES):
                        centre=np.array([(l+r)/2,0,(low+high)/2])
                        size=np.array([u+(r-l)/2,w,(high-low)/2])
                        hits=ref.triangle_box(a-centre,size)
                        found=np.bincount(idx[hits],minlength=len(sites))>0
                        code=original[:,pid]
                        mismatch=np.flatnonzero(((code==3)&~found)|((code==0)&found))
                        for m in mismatch:exceptions.append([scene,*sites[m],h,z,pid,'3d_box_sat',int(code[m]),bool(found[m])])
                        count['independent_box_sat']+=len(sites)
                    for widx,(x,y) in enumerate(WH):
                        c=np.array([x+(l+r)/2,y,(.005+2*R)/2]);sz=np.array([R+(r-l)/2,U,(2*R-.005)/2])
                        outer=ref.triangle_box(a-c,sz+EPS)
                        possible=np.bincount(idx[outer],minlength=len(sites))>0
                        # 2-D segment vs inner box SAT on the original axle-height section.
                        offset=lines[:,:,:2]-c[:2];axes=offset[:,1,:]-offset[:,0,:]
                        normals=np.stack([axes[:,1],-axes[:,0]],axis=1);half=sz[:2]-2*EPS
                        crossed=(offset.min(1)<=half).all(1)&(offset.max(1)>=-half).all(1)
                        crossed &= np.abs((normals*offset[:,0]).sum(1))<=(np.abs(normals)@half)
                        certain=np.bincount(li[crossed],minlength=len(sites))>0
                        code=original[:,3+widx]
                        for m in np.flatnonzero(((code==3)&~possible)|((code==0)&certain)):
                            exceptions.append([scene,*sites[m],h,z,widx,'wheel bounds',int(code[m]),bool(possible[m]),bool(certain[m])])
                        count['wheel_elements']+=len(sites);count['wheel_independent_clear']+=int((~possible).sum())
                        count['wheel_independent_hit']+=int(certain.sum())
                        count['wheel_secondary_inconclusive']+=int((possible&~certain).sum())
        finally:mesh.close()
    return dict(counts=count,exceptions=exceptions)
def audit():
    t=time.process_time();start=time.monotonic()
    raw=rows();results=dict(blocks())
    requested=[tuple(r[key] for key in ['scene','cx','cy','k']) for r in raw]
    need(set(requested)==set(results) and len(results)==18976,'wrong geometry coverage')
    one=cross(results)
    print('invariants',one['counts'],len(one['exceptions']),one['exceptions'][:2],flush=True)
    two=sat(results,requested)
    print('independent',two['counts'],len(two['exceptions']),two['exceptions'][:2],flush=True)
    out_once(E/'independent.json',dict(raw_actions=len(raw),raw_flip_pairs=len(raw)//2,unique=len(results),sha256=digest(E/'geometry.json'),
            checks=one,sat=two,source_sha256=digest(HERE/'audit.py')))
    need(not one['exceptions'] and not two['exceptions'],'review discrepancies')
    print('done',time.process_time()-t,time.monotonic()-start,resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
if __name__=='__main__':audit()
