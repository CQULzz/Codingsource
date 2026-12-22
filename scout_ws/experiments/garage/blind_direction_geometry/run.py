"""Single-threaded, geometry-only pass over the admitted directed inputs."""
from shape import *
from accept import B,HERE,check,QSHA,SSHA
import json,gzip,hashlib,time,resource,sys
def pack(doc):return (json.dumps(doc,separators=(',',':'),sort_keys=True,allow_nan=False)+'\n').encode()
def out_once(path,doc):
    data=pack(doc)
    if path.exists():need(path.read_bytes()==data,'different existing record')
    else:
        with path.open('xb') as f:f.write(data)
def rows():
    need(json.loads(pack(check()))==json.loads((E/'ADMISSION.json').read_bytes()),'admission mismatch')
    a=[json.loads(x) for x in (B/'queries.jsonl').read_bytes().splitlines()]
    need(len(a)==29224,'invalid queries')
    return a
def job():
    start=time.monotonic();cpu=time.process_time()
    raw=rows()
    mmap={n:sorted(set((q['cx'],q['cy']) for q in raw if q['scene']==n)) for n in Z}
    sha={s:digest(HERE/s) for s in ('shape.py','accept.py','run.py')}
    base=dict(src=sha,input_sha256=QSHA,summary_sha256=SSHA,guard_m=EPS,admission_sha256=digest(E/'ADMISSION.json'))
    work=E/'blocks';work.mkdir(exist_ok=True)
    out_once(work/'source.json',base)
    count=0;hashes={};scenes={}
    for n,keys in mmap.items():
        model=Scene(n,np.asarray(keys)*.04);scenes[n]=model.info
        try:
            for j in range(0,len(keys),96):
                path=work/f'{n}_{j:04d}.jsonl.gz'
                group=keys[j:j+96]
                if not path.exists():
                    block=[]
                    for i,y in group:
                        slot=model.local(i,y)
                        for k in range(8):
                            block.append(pack([n,i,y,k,model.direction(i,y,k,slot)]))
                    with path.open('xb') as f:f.write(gzip.compress(b''.join(block),compresslevel=3,mtime=0))
                unpacked=gzip.decompress(path.read_bytes()).splitlines()
                need([tuple(json.loads(line)[:4]) for line in unpacked]==[(n,i,y,k) for i,y in group for k in range(8)],'missing geometry')
                count+=len(unpacked);hashes[path.name]=digest(path)
                print(n,j,count,round(time.process_time()-cpu,2),round(time.monotonic()-start,2),flush=True)
        finally:model.close()
    need(count==18976,'incomplete')
    out_once(E/'geometry.json',dict(**base,geometry_keys=count,scenes=scenes,blocks=hashes))
    print('done',digest(E/'geometry.json'),time.process_time()-cpu,time.monotonic()-start,resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
if __name__=='__main__':job()
