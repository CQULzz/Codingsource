"""Seal only geometric verdicts and indisputable join identifiers. Does not access any map."""
from audit import *
from shape import bind,ct,P,I,Zf,ctx,footprint,geom,destroy
from collections import Counter
import csv,io
CODE=['clear','uncertain','touch_or_near','hit']
ST=('start','full','end')
DIFF=bind('Difference',P,P,P)
AREA=bind('Area',I,P,ct.POINTER(Zf))
LENGTH=bind('Length',I,P,ct.POINTER(Zf))
INSIDE=bind('PointOnSurface',P,P)
GETX=bind('GeomGetX',I,P,ct.POINTER(Zf))
GETY=bind('GeomGetY',I,P,ct.POINTER(Zf))
def extra_evidence(env,key,stage,j,ids):
    n,i,y,k=key
    dx,dy=D[k];length=hypot(dx,dy);ds=.04*length;c,s=dx/length,dy/length
    l,h=((0.,0.),(0.,ds),(ds,ds))[stage]
    patch=geom(footprint(i*.04,y*.04,c,s,*WH[j],l,h,0.))
    gap=DIFF(ctx,patch,env.valid.u);need(gap,'gap geometry')
    inside=INSIDE(ctx,gap);need(inside,'gap sample')
    a,b,x,z=Zf(),Zf(),Zf(),Zf()
    need(AREA(ctx,gap,ct.byref(a)) and LENGTH(ctx,gap,ct.byref(b)) and GETX(ctx,inside,ct.byref(x)) and GETY(ctx,inside,ct.byref(z)),'measurement')
    for obj in [inside,gap,patch]:destroy(ctx,obj)
    return dict(key=key,row_id=ids,stage=ST[stage],wheel=j,uncovered_area_m2=a.value if l<h else None,
            uncovered_width_m=b.value if l==h else None,point_in_difference_xy=[x.value,z.value])
def immutable(name,b):
    path=E/name
    if path.exists():need(path.read_bytes()==b,name)
    else:
        with path.open('xb') as f:f.write(b)
    return digest(path)
def main():
    t=time.process_time();w=time.monotonic()
    raw=rows();second=json.loads((E/'independent.json').read_bytes())
    need(second['sha256']==digest(E/'geometry.json') and second['source_sha256']==digest(HERE/'audit.py') and
         not second['sat']['exceptions'] and not second['checks']['exceptions'],'integrity')
    data=dict(blocks());keys=list(data);index={q:i+1 for i,q in enumerate(keys)}
    codes={};listing=defaultdict(list);narrow=Counter()
    brief={};lines=io.StringIO();out=csv.writer(lines,lineterminator='\n');ordered=tuple(joinstates(next(iter(data.values()))[0]))
    def record(group,st,trans):
        dest=brief.setdefault(group,defaultdict(Counter))
        for phase,stage in zip(ST,st,strict=True):
            for k in ordered:dest[phase+'_'+k][CODE[stage[k]]]+=1
        for k in ordered:dest['transition_'+k][trans[k]]+=1
    for key,stages in data.items():
        st=[joinstates(stage) for stage in stages];tr={k:verdict(st[0][k],st[1][k]) for k in ordered}
        codes[key]=st,tr
        for level in ('unique',key[0]+'_unique'):record(level,st,tr)
    columns=['id','scene','version','cx','cy','k','dx','dy','base_z_m','geometry_id']
    out.writerow(columns+[stage+'_'+k for stage in ST for k in ordered]+['transition_'+k for k in ordered])
    for i,q in enumerate(raw,1):
        key=tuple(q[k] for k in ['scene','cx','cy','k'])
        listing[key].append(i)
        st,tr=codes[key]
        out.writerow([i]+[q[k] for k in columns[1:-1]]+[index[key]]+[CODE[x[k]] for x in st for k in ordered]+[tr[k] for k in ordered])
        for level in ('raw',q['scene']+'_raw',q['scene']+'_v'+str(q['version'])):record(level,st,tr)
    rawbytes=lines.getvalue().encode()
    need(len(rawbytes.splitlines())==len(raw)+1,'row loss')
    records=csv.DictReader(io.StringIO(lines.getvalue()))
    flippairs=0;flip_index={}
    for num,(q,o) in enumerate(zip(raw,records,strict=True),1):
        need(int(o['id'])==num and all(str(q[k])==o[k] for k in q),'join order')
        key=keys[int(o['geometry_id'])-1]
        need(key==tuple(q[k] for k in ('scene','cx','cy','k')),'geometry key')
        rev=(q['scene'],q['version'],q['cx'],q['cy'],q['k']%4)
        vector=tuple(o['start_'+k] for k in ordered)
        if rev in flip_index:
            need(vector==flip_index.pop(rev),('flip',rev));flippairs+=1
        else:flip_index[rev]=vector
    need(not flip_index and flippairs==14612,'incomplete pairs')
    details=[];miss=[]
    for num,key in enumerate(keys,1):
        stages=data[key]
        details.append(pack(dict(geometry_id=num,key=key,ids=listing[key],states=stages)))
        for phase,r in enumerate(stages):
            if max(r['f'])==3 and not any(r['p'][:2]):
                miss.extend([(key,phase,j) for j,c in enumerate(r['f']) if c==3])
    extras=[]
    for scene in sorted({key[0] for key,_,_ in miss}):
        centres=np.array(sorted(set((key[1],key[2]) for key in keys if key[0]==scene)))*.04
        env=Scene(scene,centres)
        try:
            for key,phase,j in miss:
                if key[0]==scene:extras.append(extra_evidence(env,key,phase,j,listing[key]))
        finally:env.close()
    status={'actions.csv':immutable('actions.csv',rawbytes),
        'details.jsonl.gz':immutable('details.jsonl.gz',gzip.compress(b''.join(details),compresslevel=6,mtime=0))}
    meta=dict(input_sha256=QSHA,summary_sha256=SSHA,geometry_sha256=digest(E/'geometry.json'),
          independent_sha256=digest(E/'independent.json'),export_sha256=digest(HERE/'export.py'),result_sha256=status,
          rows=len(raw),physical_keys=len(keys),page_flip_pairs=flippairs,unique_flip_pairs=second['checks']['counts']['flipped_starts'],
          critical_continuous_support=extras,groups=brief)
    out_once(E/'summary.json',meta)
    print('artifacts',status,flush=True)
    for tag in ['raw','unique','indoor_raw','tunnel_raw']:
        print(tag,{key:dict(brief[tag]['transition_'+key]) for key in ['base','wheel','solids','body','pad','support','solids_support']})
    print('extra',extras)
    print('done',digest(E/'summary.json'),time.process_time()-t,time.monotonic()-w,resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
if __name__=='__main__':main()
