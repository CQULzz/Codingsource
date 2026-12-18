"""Support accounting before asking for any score. No HT access or visibility inference."""
from .motion import T,geometry
from .graph import initial

def root_box(d):
    foot,_=geometry(d.origin,d.root,(0.,0.))
    src={'direct':[],'missing':[],'wall':[],'outside':[]}
    for q in sorted(foot):
        reason=d.supply(q)
        src[{'pass':'direct','support':'missing'}.get(reason,reason)].append(q)
    gaps=sorted(src['missing']+src['outside'])
    return dict(**src,total=len(foot),counts={k:len(v) for k,v in src.items()},
                first_missing=gaps[0] if gaps else None,first_wall=src['wall'][0] if src['wall'] else None,
                supported=len(foot)==len(src['direct']))

def local(d):
    rows=[]
    for c,a in initial(d.root):
        b,r=geometry(d.origin,d.root,a)
        blocked=[(q,d.supply(q)) for q in sorted(b) if d.supply(q)!='pass']
        frontier=[]
        for x,y,k,z in sorted(r):
            center=(x-T.OFF[k][0],y-T.OFF[k][1])
            frontier.append(dict(key=(x,y,k,z),centre=center,centre_support=d.supply(center),
                         front_support=d.supply((x,y)),context=(x,y) in d.context))
        rows.append(dict(cmd=c,ds_m=a[0],dyaw_rad=a[1],body_cells=len(b),deficits=blocked,
                         readers=frontier,authorized=False))
    return rows

def diagnostic(d,exec_keys):
    x,y=d.root[:2];a,b=d.origin
    def key(q):
        i,j=q
        return ((a+i*T.S-x)**2+(b+j*T.S-y)**2,i,j)
    # The eight nearest front cells are selected BEFORE screening the eight possible centres.
    from heapq import nsmallest
    cells=nsmallest(8,(q for q in d.direct if q in d.context and d.supply(q)=='pass'),key=key)
    out=[];paid=set(v[:2] for v in exec_keys)
    for i,j in cells:
        valid=[];blocked=[]
        for k,(dx,dy) in enumerate(T.OFF):
            xy=(i-dx,j-dy);why=d.supply(xy)
            if why=='pass':valid.append((k,xy))
            else:blocked.append((k,xy,why))
        out.append(dict(xy=(i,j),distance2_m=key((i,j))[0],compatible=valid,excluded=blocked,
                        execution_overlap=(i,j) in paid,for_execution=False))
    return out

