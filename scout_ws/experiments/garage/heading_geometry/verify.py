"""Independent SAT checks, exact straight circular-wheel intersections, and source binding."""
from ledger import *
from native import BOXES, BANDS, EPS, TIRE, WHEELS, Mesh, np, clip
import tarfile
def slabs(poly,dim,low,high):
    out=poly
    for sign,lo in ((1,low),(-1,high)):
        old=out;out=[]
        for i,b in enumerate(old):
            a=old[i-1]
            v=(a[dim]-lo)*sign;u=(b[dim]-lo)*sign
            if (v>=0)!=(u>=0):out.append(a+(b-a)*v/(v-u))
            if u>=0:out.append(b)
    return out
def cyl(tri,x,y,d,e):
    # A solid of revolution around local y swept along local x. Restrict
    # triangles to tread width and z>=5 mm, then compute 2-D distance from
    # the projected convex set to the centre segment [x,x+d] at z=R.
    pts=slabs(tri,1,y-TIRE-e,y+TIRE+e)
    pts=slabs(pts,2,.005-e,.32918+e)
    if not pts:return None
    reach=.16459+e
    # Squared distance to the segment is quadratic on each of 3 x pieces.
    # In the middle, project to the z interval. To either side, project
    # to the nearer endpoint (or accept if the endpoint lies in the polygon).
    best=float('inf')
    for j,(l,h) in enumerate([(-10.,x),(x,x+d),(x+d,10.)]):
        ps=slabs(pts,0,l,h)
        if not ps:continue
        if j==1:
            zs=[z[2] for z in ps];best=min(best,max(0.,min(zs)-.16459,.16459-max(zs)))
        else:
            ref=x if j==0 else x+d
            # The reference lies exactly on the edge of this half-plane,
            # so an interior zero is necessarily on a clipped edge too.
            for i,b in enumerate(ps):
                a=ps[i-1];dx,dz=b[0]-a[0],b[2]-a[2]
                ax,az=a[0]-ref,a[2]-.16459
                norm=dx*dx+dz*dz
                t=max(0.,min(1.,-(ax*dx+az*dz)/norm)) if norm>0 else 0.
                best=min(best,m.hypot(ax+t*dx,az+t*dz))
    return float(best-reach)
def confirm(env,p,d,result):
    i,j=[m.floor(v*4) for v in p[:2]]
    ids=env.near(i,j,(.005-EPS,1.+EPS),1.)
    local=env.m[ids]-np.array([*p[:2],F])
    local[:,:,:2]=local[:,:,:2]@env.old.rotation(p[2])
    out={};cyls=[]
    for k,boxes in BOXES.items():
        low,high=BANDS[k];flag=set()
        for x,y,a,b in boxes:
            c=np.array([x+d/2,y,(low+high)/2]);size=np.array([a+d/2,b,(high-low)/2])
            flags=env.old.triangle_box(local-c,size)
            flag.update(map(int,ids[flags]))
            if flags.any():
                inner=env.old.triangle_box(local[flags]-c,size-EPS)
                need(inner.any(),('near-contact',k,p,d))
            if k=='wheel_boxes':
                for index in np.flatnonzero(flags):
                    margins=[cyl(local[index],x,y,d,s) for s in (-EPS,0.,EPS)]
                    signs=[v is not None and v<=0 for v in margins]
                    if not all(v==signs[0] for v in signs):
                        classification='unresolved'
                    else:classification='intersection' if signs[0] else 'clear'
                    cyls.append(dict(face=int(ids[index]),wheel=[x,y],classification=classification,radial_margin_m=margins[1]))
        need(bool(flag)==result[k]['intersects'] and (not flag or result[k]['face'] in flag),('SAT discrepancy',k,p,d,flag,result[k]))
        out[k]=sorted(flag)
    out['wheel_details']=cyls
    out['cylinder']=('intersection' if any(c['classification']=='intersection' for c in cyls) else
        'unresolved' if any(c['classification']=='unresolved' for c in cyls) else 'clear')
    return out
def alternative_sweeps(env,r):
    p=r['start'];d,w=r['d'],r['w']
    i,j=[m.floor(z*4) for z in p[:2]]
    ids=env.near(i,j,(-.5,1.01),1.)
    tri=env.m[ids]
    a=np.array([*p[:2],F,p[2]])
    b=np.array([*r['end'][:2],F,p[2]+w])
    for k in ('body','padded'):
        env.old.HALF=np.array(BOXES[k][0][2:]);env.old.RADIUS=float(np.linalg.norm(env.old.HALF))
        steps=max(1,m.ceil((abs(d)+env.old.RADIUS*abs(w))/.015))
        for n in range(steps):
            x=a+(b-a)*n/steps;y=a+(b-a)*(n+1)/steps
            need(not env.old.swept_box(tri,x,y).any(),('native SAT flag',r['arm'],r['v'],k))
            if k=='body':
                for z in [x,y]:
                    _,dz=env.old.ground(tri,z)
                    need(np.isfinite(dz).all() and np.max(abs(dz))<=.02,'ground')
def align():
    # Check this version of the frozen tracking and ingress code by hash only.
    q=FOLD['probe'];old=read(q/'sources.json')
    check='src/scout_sim/scripts/execute_path.py';need(digest(WS/check)==old[check],'tracker')
    code={check:old[check]}
    with tarfile.open(q/'navigation_src.tar.gz') as tf:
        for name in ['engine','motion','lattice']:
            k=f'src/scout_navigation/scout_navigation/{name}.py'
            code[k]=sha256(tf.extractfile(k).read()).hexdigest()
            need(code[k]==old[k],k)
    hist=read(q/'history.json')
    need(digest(q/'audit.jsonl')==hist['sha256']['audit.jsonl'],'path summaries')
    tr=lines(q/'trajectory.jsonl')
    path={r['stamp_ns']//10**8:r for r in lines(q/'audit.jsonl') if r['topic']=='path'}
    out=[]
    for v in (725,726):
        r=tr[v];s=r['source_status'];x,y,h=s['measured_pose'][:3]
        grid=s['grid_root']
        need(s['word'][:2]=='+F' and grid[2]==13 and r['signed_m']>0 and not r['turn_rad'],'skipped symbol')
        if v==725:
            need(s['revalidated'] and tr[721]['source_status']['ingress']=='+R+' and tr[721]['source_status']['word'][2:]==s['word'],'suffix')
            yaw=m.atan2(-2.,1.)
            tx,ty=(grid[0]+1)*H,(grid[1]-2)*H
        else:
            need(s['ingress']=='+F-' and not s['revalidated'],'entry')
            tx,ty=grid[0]*H,grid[1]*H
            yaw=m.atan2(ty-y,tx-x)
        delta=m.remainder(yaw-h,m.tau);bearing=m.atan2(ty-y,tx-x)
        rem=m.hypot(tx-x,ty-y);ds=min(.06,rem)
        need(0<delta<1e-6 and abs(m.remainder(bearing-h,m.tau))<1e-6 and abs(ds-r['signed_m'])<1e-10,'yaw tolerance')
        need(path[v]['poses']==s['path_poses'] and path[v]['start'][:2]==[x,y],'path summary')
        out.append(dict(v=v,leading=s['word'][:3],actual_step_m=r['signed_m'],estimated_pivot_rad=delta,
                       estimated_target=[tx,ty],predicted_step_m=ds,path_summary=path[v]))
    return dict(scope='inferred from logged chart and word; intermediate Path messages unavailable',sha256=code,mismatch=out)
def main():
    files=lock();env=Mesh(files)
    try:
        a=read(D/'ledger.json');b=read(D/'surfaces.json')
        need(digest(D/'surfaces.json')=='4b09af33eedfdd8afd7af8a8692c8e06eb4ec736bade582c81c74f2c25cdec62','surfaces')
        for r,f in zip(a['intervals'],b['actual'],strict=True):
            need((r['arm'],r['v'])==(f['arm'],f['v']) and f['checks']['full_clear'],'actual flags')
            alternative_sweeps(env,r)
        checks=[]
        for q in b['probes']:
            status=dict(key=q['key'],inverse=q['inverse'])
            for k,ds in (('initial',0.),('full',q['d'])):
                status[k]=confirm(env,q['start'],ds,q[k])
            checks.append(status)
        save(D/'independent.json',dict(surface_sha256=digest(D/'surfaces.json'),actual_native_sat_and_ground_clear=len(a['intervals']),
               tracker=align(),straight_probe_sat=checks))
    finally:env.close()
if __name__=='__main__':main()
