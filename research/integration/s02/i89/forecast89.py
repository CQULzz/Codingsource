"""Conditional local terrain opportunities from *delivered hits*, never a range simulator."""
import math
from ..i87.contract87 import T, pose, need, digest
from ..i87.frontier87 import identity

CELL=.04


def key(x,y):
    return math.floor(x/CELL+.5),math.floor(y/CELL+.5)


def at(start,effective,off):
    """Position at a beam firing, with the actual wire increments, not the package end."""
    need(0<=off<T, 'beam_outside_packet')
    x,y,h=start[:3]
    prev=0
    for until,d,a in effective:
        if off<=until:
            f=(off-prev)/(until-prev)
            return x+d*f*math.cos(h), y+d*f*math.sin(h),h+a*f
        x,y,h=x+d*math.cos(h),y+d*math.sin(h),h+a
        prev=until
    raise ValueError('incomplete_wire')


def move_point(xy,src,dst):
    x,y=xy[0]-src[0],xy[1]-src[1]
    h=dst[2]-src[2]
    c,s=math.cos(h),math.sin(h)
    return dst[0]+c*x-s*y,dst[1]+s*x+c*y


def veto_crossing(o,p,veto):
    """2-D segment test. Touch at corner counts conservatively. Unknown is not LOS."""
    if not veto:
        return False
    ax,ay=o[0]/CELL+.5,o[1]/CELL+.5
    bx,by=p[0]/CELL+.5,p[1]/CELL+.5
    ix,iy,ex,ey=map(math.floor,(ax,ay,bx,by))
    dx,dy=bx-ax,by-ay
    sx,sy=(1 if dx>0 else -1),(1 if dy>0 else -1)
    ux=1/abs(dx) if dx else math.inf
    uy=1/abs(dy) if dy else math.inf
    tx=abs(ix+(sx>0)-ax)*ux if dx else math.inf
    ty=abs(iy+(sy>0)-ay)*uy if dy else math.inf
    # At an exact grid line, test both sides (including endpoint-only contact).
    for x,y in ((ax,ay),(bx,by)):
        for i in (math.ceil(x)-1,math.floor(x)):
            for j in (math.ceil(y)-1,math.floor(y)):
                if (i,j) in veto:
                    return True
    for _ in range(2+abs(ix-ex)+abs(iy-ey)):
        if (ix,iy) in veto or (dx==0 and ax.is_integer() and (ix-1,iy) in veto) or (
                dy==0 and ay.is_integer() and (ix,iy-1) in veto):
            return True
        if min(tx,ty)>=1.:
            return False
        if abs(tx-ty)<1.e-12:
            if (ix+sx,iy) in veto or (ix,iy+sy) in veto:
                return True
            ix,iy,tx,ty=ix+sx,iy+sy,tx+ux,ty+uy
        elif tx<ty:
            ix,tx=ix+sx,tx+ux
        else:
            iy,ty=iy+sy,ty+uy
    raise ValueError('unresolved_veto_segment')


def candidate(o,p,*,unknown,direct,seen,veto):
    """No heartbeat, unobserved centre, prior or negative return is evidence here."""
    xy=key(*p)
    if xy not in unknown or xy in seen or xy in direct or xy in veto:
        return None
    x,y=xy
    if not any(q in direct and q not in veto for q in ((x+1,y),(x-1,y),(x,y+1),(x,y-1))):
        return None
    if veto_crossing(o,p,veto):
        return None
    return xy


def anchors(frame,page,direct,veto):
    """Use one accepted same-packet witness per directly supported XY. Never guess a ray."""
    need(frame.cloud_sha256==page['source_digest'] and frame.i==page['i'] and
         frame.start_ns==page['source_ns'] and frame.end_ns==page['end_ns'], 'wrong_beam_origin')
    x0,y0=page['low']
    start=(*frame.start_pose,frame.start_gear)
    out=[]
    src=page['selected_source_ns']
    ray=page['source_beam']
    fired=page['source_fired_ns']
    for hit in frame.points:  # monotone order guaranteed by binding70.validate
        o,p=hit['o'],hit['p']
        if not p[2]<o[2]:
            continue
        end=float(p[0]),float(p[1])
        x,y=key(*end)
        if (x,y) not in direct or (x,y) in veto:
            continue
        ij=y-y0,x-x0
        b=int(hit['id'])
        if int(src[ij])!=frame.start_ns or int(ray[ij])!=b:
            continue
        t=int(hit['off'])
        need(int(fired[ij])==frame.start_ns+t,'accepted_witness_clock')
        out.append((t,b,(x,y),at(start,frame.effective,t),(float(o[0]),float(o[1])),end))
    return tuple(out)


class View:
    """Same-bundle equivariance under planar motion. Unknown surface height is a hypothesis."""
    def __init__(self,*,frame,page,direct,unknown,veto,seen):
        self.direct,self.unknown=map(frozenset,(direct,unknown))
        self.seen,self.veto=map(frozenset,(seen,veto))
        need(self.direct<=self.seen and not self.direct & self.unknown,'observed_layer')
        self.basis=anchors(frame,page,self.direct,self.veto)
        self.source=page['token']
        self.cache={}

    def witnesses(self,packet):
        start=pose(packet['start'])
        eff=tuple(map(tuple,packet['effective']))
        k=(start,eff)
        if k not in self.cache:
            found={}
            for t,b,xy,src,o,hit in self.basis:
                dst=at(start,eff,t)
                if src==dst:
                    continue
                p=move_point(hit,src,dst)
                if key(*p) not in self.unknown:
                    continue
                a=move_point(o,src,dst)
                dest=candidate(a,p,unknown=self.unknown,direct=self.direct,seen=self.seen,veto=self.veto)
                if dest is not None:
                    found.setdefault(identity(dest),(b,t,xy))
            self.cache[k]=found
        return self.cache[k]

    def events(self,route):
        found=set()
        events=[]
        for i,p in enumerate(route,1):
            ids=self.witnesses(p).keys()
            events.extend([i*T,k] for k in sorted(ids-found))
            found.update(ids)
        return events

    def summary(self):
        return dict(model='delivered_downward_hit_local_level_4cm',parent=self.source,
                    witnesses=len(self.basis),bundle_sha256=digest(self.basis),
                    packets=[dict(wire_start_sha256=digest(k),events=len(v),
                                  witness_sha256=digest(v)) for k,v in self.cache.items()],
                    delivery='packet_end',confirmed_visibility=False,
                    extrapolation=True,prior_as_ground=False)
