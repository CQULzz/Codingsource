"""World-coordinate comparison. Only a fresh complete mask can be the reference."""
from .masks import align,positions,LEVELS,T,need,tile,SIDE,bits_of

def delta(old,new,common):
    # old, new are already aligned. Ingress/egress of the crop are not in common.
    return (old&new&common, old&~new&common, new&~old&common)

def cell_changed(previous,current,window):
    """A full local adjacency equality certificate. Compare in one coordinate system."""
    need(previous.keys()==current.keys(),'motion dictionary changed')
    return any((previous[k]^current[k])&window for k in previous)

def transfer_cache(previous,fresh):
    """Transfer only unfiltered, terminal-independent costs. Never transfer a verdict."""
    old=previous.grid;cur=fresh.grid;copied=[];invalid=[];maps={}
    for key,rows in previous.cache.items():
        level,s=key;x,y=tile(s)
        if level not in maps:
            maps[level]={k:align(z,old.low,cur.low) for k,z in old.tables[level].items()}
        xy=tuple((x*SIDE+i,y*SIDE+j) for i in range(SIDE) for j in range(SIDE))
        region=bits_of(cur.low,xy)
        old_region=bits_of(old.low,xy)
        overlap_old=align(cur.dm,cur.low,old.low)
        clipped=any(z&old_region&~overlap_old for z in old.tables[level].values())
        if (not cur.ok(s,'S',level) or clipped or
            cell_changed(maps[level],cur.tables[level],region)):
            invalid.append(key)
        else:
            fresh.cache[key]=rows
            copied.append(key)
    return dict(reused_cost_rows=copied,invalidated_rows=invalid,authorization_reused=False)

def reconcile(old,cur):
    need(cur.i==old.i+1,'missing predecessor')
    overlap=align(old.dm,old.low,cur.low)&cur.dm
    out={}
    for grade in LEVELS:
        total=dict(retained_geometry=0,withdrawn=0,newly_supported=0,
                   entered_supported=0,exited_supported=0)
        detail=[]
        for h in range(16):
            for c in T.CMDS:
                original=old.tables[grade][h,c];b=cur.tables[grade][h,c]
                a=align(original,old.low,cur.low)
                stay,down,up=delta(a,b,overlap)
                total['retained_geometry']+=stay.bit_count()
                total['withdrawn']+=down.bit_count()
                total['newly_supported']+=up.bit_count()
                total['entered_supported']+=(b&~overlap).bit_count()
                total['exited_supported']+=original.bit_count()-a.bit_count()
                if down or up:
                    detail.append(dict(h=h,c=c,
                        first_loss=next(positions(cur.low,down),None),
                        first_gain=next(positions(cur.low,up),None),
                        losses={k:(m&down).bit_count() for k,m in cur.rows[h,c].items() if m&down},
                        previous={k:(align(m,old.low,cur.low)&up).bit_count()
                                  for k,m in old.rows[h,c].items() if up}))
        out[grade]=dict(**total,changes=detail)
    return dict(previous=old.token,current=cur.token,all_authority_retired=True,
                common_world_origins=overlap.bit_count(),levels=out)

def check_proposal(grid,proposed,level):
    """Dense bitsets per physical arc, all positions; g is irrelevant only to the physical gate."""
    need(level in ('strict','paid'),'permission level only')
    domain={(h,c) for h in range(16) for c in T.CMDS}
    need(type(proposed) is dict and set(proposed)==domain,'all heading-command masks required')
    nopen=nclosed=0;first=[]
    for h,c in sorted(domain):
        p=proposed[h,c];ref=grid.tables[level][h,c]
        need(type(p) is int and p>=0 and not p&~grid.dm,'bad bitset or row padding')
        extra=p&~ref;lost=ref&~p
        nopen+=extra.bit_count();nclosed+=lost.bit_count()
        if extra or lost:
            first.append((h,c,next(positions(grid.low,extra),None),next(positions(grid.low,lost),None)))
    return dict(excess_open=nopen,excess_closed=nclosed,first_per_type=first,
                denominator=64*grid.dm.bit_count(),agrees=not(nopen or nclosed))

