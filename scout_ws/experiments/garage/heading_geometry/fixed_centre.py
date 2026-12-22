"""Same physical centre, two neighbouring heading hypotheses. Archived bytes only."""
from ledger import *
from native import Mesh,BOXES
from verify import confirm
D2=D/'fixed_centre_01'
def version():
    files=lock()
    doc=D2/'INPUTS.sha256'
    need(digest(doc)=='000a032118dbc670738b86b3376fa01416e5dc41b20d0d7fda78d7154b805938','registration')
    for line in doc.read_text().splitlines():
        code,path=line.split('  ')
        need(digest(D2/path)==code,path)
    return files
def neighbours(h):
    x=h*4/m.pi
    if abs(x-round(x))<1.e-10:x=round(x)
    return m.floor(x)%8,m.ceil(x)%8
def query(g,q):
    s=g.value(q)
    f={k:g.value(q,k) for k in ('ob','v','ph','me','hard','expired','fresh')}
    valid=f['v']==1 and f['ph']==1 and f['ob']==0
    need(valid==(s is not None),'HT mask')
    return dict(q=q,s=s,flags=f)
def audit():
    files=version(); mesh=Mesh(files)
    try:
        entries=[s for s in read(D/'ledger.json')['intervals'] if s['selection']]
        cache={};trace=[];spots=[];centres={};frames=0
        def geom(c,h):
            k=(*c,h)
            if k not in cache:
                start=[*c,h*m.pi/4];ds=.04*m.sqrt(2.)
                def measures(d):
                    o=mesh.run(start,d,0.)
                    z=confirm(mesh,start,d,o)
                    return dict(ground=o['ground'],clear=o['full_clear'],cylinder=z['cylinder'],wheel_details=z['wheel_details'],
                         slab_bounds_m={tag:o[tag]['bounds_m'] for tag in BOXES},faces={tag:o[tag]['face'] for tag in BOXES},
                         intersections={tag:z[tag] for tag in BOXES})
                cache[k]=dict(index=len(cache),start=start,step_m=ds,initial=measures(0.),full=measures(ds))
            return cache[k]['index']
        for name,base in FOLD.items():
            archive=read(base/'rejection_cdr.json')
            need(archive['sha256']==read(base/'history.json')['sha256']['rejection_cdr.zip'],'archive index')
            with ZipFile(base/'rejection_cdr.zip') as z:
                for r in entries:
                    if r['arm']!=name:continue
                    v=r['v'];frames+=1
                    item=archive['frames'][str(v*10**8)]['/scout/ht']
                    raw=z.read(item['name'])
                    need(sha256(raw).hexdigest()==item['sha256']==r['ht'],'different HT')
                    g=CDR(raw,v).grid()
                    t=r['pairs'][0]['A']['gate']
                    def pick(scope,num,p,cell,orig):
                        l,u=neighbours(p[2]);k=orig['key'][2]
                        need(k in (l,u),'nearest bin')
                        obs=[]
                        for h in (l,u):
                            q=(cell[0]+OFF[h][0],cell[1]+OFF[h][1],h)
                            data=query(g,q)
                            if h==k:need(list(q)==orig['key'] and data['s']==orig['score'],'A mismatch')
                            data.update(centre=geom(p[:2],h),quantized=geom([cell[0]*H,cell[1]*H],h))
                            obs.append(data)
                        row=dict(arm=name,v=v,scope=scope,index=num,kind=r['kind'],command=r['first_command'],
                            centre=list(p),cell=list(cell),nearest=k,gate=t,L=obs[0],U=obs[1],source=r['ht'])
                        trace.append(row)
                        if scope=='witness':
                            key=(name,v,*cell,l,u)
                            if key not in centres:
                                centres[key]=row
                            else:
                                prev=centres[key]
                                need(all(prev[x]['quantized']==row[x]['quantized'] and prev[x]['s']==row[x]['s'] for x in ('L','U')),'grid differs')
                    p=r['start']
                    for n,c in enumerate(product(cells(p[0]),cells(p[1]))):
                        h=m.floor(m.remainder(p[2],m.tau)*4/m.pi+.5)%8
                        a=[o['A'] for o in r['pairs'] if o['A']['key']==[c[0]+OFF[h][0],c[1]+OFF[h][1],h]]
                        need(a,('missing start A',name,v))
                        pick('source',n,p,c,a[0])
                    for n,o in enumerate(r['pairs']):
                        a=o['A'];p=o['witness_xyyaw'];x,y,k=a['key'];c=x-OFF[k][0],y-OFF[k][1]
                        need(c[0] in cells(p[0]) and c[1] in cells(p[1]),'anchor drift')
                        pick('witness',n,p,c,a)
                    if name=='detour' and v in (903,904):
                        # Retain the two fixed pixels as well as the actual moving keys.
                        qset={(92,393,1),(88,395,1),(88,395,2)}
                        for pair in r['pairs']:
                            qset.update(tuple(pair[k]['key']) for k in ['A','B','B_s2'])
                        for q in sorted(qset):
                            actual=[k for k in ['A','B','B_s2'] if any(tuple(p[k]['key'])==q for p in r['pairs'])]
                            spots.append(dict(v=v,**query(g,q),actual_roles=actual,inverse_grid=geom(invert(q,'grid')[:2],q[2])))
        need(frames==89 and sum(r['scope']=='witness' for r in trace)==326,'scope change')
        geometry=list(cache.values())
        def summary(group,tag):
            out=Counter();patterns=Counter()
            for r in group:
                pair=(r['L'],r['U'])
                nums=[z['s'] for z in pair]
                res=[geometry[z[tag]]['full'] for z in pair]
                out['rows']+=1
                if pair[0]['q'][2]==pair[1]['q'][2]:
                    out['coincident']+=1;continue
                out['different_bins']+=1
                state=['missing' if x is None else 'high' if x>=r['gate'] else 'low' for x in nums]
                clear=[s['clear'] for s in res];cyl=[s['cylinder']=='intersection' for s in res]
                out['two_clear']+=all(clear);out['one_clear']+=clear[0]!=clear[1];out['no_clear']+=not any(clear)
                out['wheel_one']+=cyl[0]!=cyl[1];out['wheel_both']+=all(cyl);out['wheel_none']+=not any(cyl)
                if 'missing' in state:out['unavailable']+=1
                elif state[0]!=state[1]:out['score_cross']+=1
                else:out['both_'+state[0]]+=1
                order=[0,1] if pair[0]['q'][2]==r['nearest'] else [1,0]
                patterns['/'.join(state[j]+('-clear' if clear[j] else '-flag')+('-wheel' if cyl[j] else '') for j in order)]+=1
            return dict(counts=out,ordered_nearest_other=patterns)
        results={};selections=[('source',[t for t in trace if t['scope']=='source'],'centre'),
            ('witness',[t for t in trace if t['scope']=='witness'],'centre'),('grid',list(centres.values()),'quantized')]
        tables=[];figure=[]
        for label,group,kind in selections:
            results[label]=dict(all=summary(group,kind),by_kind={tag:summary([q for q in group if q['kind']==tag],kind) for tag in ['off_F','off_R','turn']})
            for t in group:
                a={k:t[k] for k in ['arm','v','index','kind','cell','gate','nearest']};a['set']=label
                a['xy']=t['centre'][:2] if kind=='centre' else [H*i for i in t['cell']]
                a['reference_yaw_deg']=m.degrees(t['centre'][2]) if kind=='centre' else None
                for role in ['L','U']:
                    now=t[role];phys=geometry[now[kind]]
                    a[role+'_key']=now['q'];a[role+'_s']=now['s'];a[role+'_geom_id']=phys['index']
                    a[role+'_wheel0']=phys['initial']['cylinder'];a[role+'_wheel']=phys['full']['cylinder']
                    a[role+'_clear']=phys['full']['clear'];a[role+'_padded_lo_m']=phys['full']['slab_bounds_m']['padded'][0]
                tables.append(a)
                if a['arm']=='detour' and a['v'] in (903,904):figure.append(a)
        save(D2/'matching.json',dict(frames=frames,step=.04*m.sqrt(2.),summary=results,observations=trace,geometry=geometry,published=spots))
        save(D2/'overview.json',dict(frames=frames,geometries=len(cache),summary=results,figure=figure,published=spots))
        def sheet(name,rows):
            import io,csv
            stream=io.StringIO()
            w=csv.DictWriter(stream,list(rows[0]),lineterminator='\n');w.writeheader()
            for row in rows:w.writerow({k:json.dumps(x,separators=(',',':')) if isinstance(x,(list,tuple)) else x for k,x in row.items()})
            p=D2/name;data=stream.getvalue().encode()
            if p.exists():need(p.read_bytes()==data,'previous table')
            else:
                with p.open('xb') as h:h.write(data)
        sheet('fixed.csv',tables);sheet('v903_904.csv',figure)
        print(len(trace),len(geometry),len(centres),[(k,v['all']) for k,v in results.items()])
    finally:mesh.close()
if __name__=='__main__':audit()
