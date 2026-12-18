"""N85. Fixed world lattice, no query, root trace, device, score request or publication."""
from functools import lru_cache
from ..n84.motion import T,geometry,need
from ..n84.access import centre

N=241
PITCH=288  # padding exceeds every footprint shift, including the two-cell travel steps
SIDE=20
LEVELS=('strict','paid','pending','possible')
CATEGORIES=('direct','prior','unpaid','prior_unpaid','missing','low','veto','outside')
def tile(xy):
    return xy[0]//SIDE,xy[1]//SIDE

def pull(mask,dx,dy):
    """Result bit i reads source i+(dx,dy). Only used between zero-padded rows."""
    need(abs(dx)<PITCH-N,'horizontal wrap risk')
    n=dx+dy*PITCH
    return mask>>n if n>=0 else mask<<-n

@lru_cache(32)
def strip_mask(dx,dy):
    lo=max(0,-dx);width=N-abs(dx)
    row=((1<<width)-1)<<lo
    return sum(row<<(PITCH*j) for j in range(max(0,-dy),min(N,N-dy)))

def domains(low):
    return strip_mask(0,0)

def align(bits,old,new):
    """Remap a clipped 241-square bitset by world coordinates, even for large shifts."""
    dx,dy=old[0]-new[0],old[1]-new[1]
    if abs(dx)>=N or abs(dy)>=N:return 0
    # Clip columns BEFORE a linear shift to forbid wrap even at offsets > padding.
    strip=strip_mask(dx,dy)
    n=dx+PITCH*dy
    return (bits&strip)<<n if n>=0 else (bits&strip)>>-n

def bits_of(low,points):
    buf=bytearray((N*PITCH)//8);a,b=low
    for x,y in points:
        i,j=x-a,y-b
        if 0<=i<N and 0<=j<N:
            u=i+j*PITCH;buf[u>>3]|=1<<(u&7)
    return int.from_bytes(buf,'little')

def positions(low,mask):
    while mask:
        z=mask & -mask
        y,x=divmod(z.bit_length()-1,PITCH)
        yield x+low[0],y+low[1]
        mask^=z

def partition(dm,inside,hard,low,supported,measured,scored,okay,possible,scorable):
    """Priority outside > veto > risk > missing. Overlaps remain available to audits.
    Inside, hard, low, supported and measured cover ALL required support cells.
    scored, okay, possible, scorable are conjunctions over the directional readers.
    """
    clear=inside&~(hard|low)&supported
    paid=clear&okay;strict=paid&measured&scored
    wait=clear&possible&~paid
    pure=wait&measured&scorable
    return dict(direct=strict,prior=paid&~strict,unpaid=pure,prior_unpaid=wait&~pure,
                missing=inside&~(hard|low|paid|wait),low=inside&low&~hard,
                veto=inside&hard,outside=dm&~inside)

def layer(row,level):
    need(level in LEVELS,'bad proof level')
    if level=='strict':return row['direct']
    if level=='pending':return row['direct']|row['unpaid']
    paid=row['direct']|row['prior']
    return paid if level=='paid' else paid|row['unpaid']|row['prior_unpaid']

@lru_cache(maxsize=80)
def template(h,c):
    """N84.Layer at fixed zero residual. No T72 object needed to compute geometry."""
    p=(0.,0.,T.TH[h],0)
    action=T.signed(h,c) if c!='S' else (0.,0.)
    body,keys=geometry((0.,0.),p,action)
    a,b=T.template((0.,0.),h,c,'front')
    body.update(a);keys.update(b)
    all_cells=body|{key[:2] for key in keys}|{centre(key) for key in keys}
    return tuple(sorted(body)),tuple(sorted(keys)),tuple(sorted(all_cells))

def offsets(h,c):
    return T.step((0,0,h),c) if c!='S' else (0,0,h)

def actual(v,c):
    x,y,h=v[:3]
    b,k,_=template(h,c)
    return ([(x+i,y+j) for i,j in b],[(x+i,y+j,z,t) for i,j,z,t in k])

def cross_mask(low,dm,dx,dy):
    """Both non-unit and diagonal steps use actual endpoint tile indices."""
    a,b=low
    line=sum(1<<x for x in range(N) if (x+a)//SIDE!=(x+a+dx)//SIDE)
    wide=(1<<N)-1
    return dm&sum((wide if (b+y)//SIDE!=(b+y+dy)//SIDE else line)<<(y*PITCH) for y in range(N))

class Masks:
    """All 64 physical atom masks and 16 parked masks, including disconnected components."""
    def __init__(self,d):
        self.low=d.low;self.token=d.token;self.dm=dm=domains(self.low)
        self.i=d.i;self.version=d.ref['version']
        pack=lambda p:bits_of(self.low,p)
        self.unvisited=un=pack(d.unvisited)
        blocked=pack(d.latched);meas=pack(d.direct)&~blocked
        zone=pack(d.zone);support=(meas|zone)&~blocked
        sc=pack(d.scorable);ev=pack(d.evaluated)
        need(not ev&~sc and not un&~meas,'unsupported evidence')
        # d comes from the accepted N84 publication, whose update checked every low gate.
        lowsets={(k,g):[] for k in range(8) for g in (50,65)}
        for x,y,k,g in d.risk:lowsets[k,g].append((x,y))
        risks={k:pack(v) for k,v in lowsets.items()}
        self.rows={};self.touch={};self.wholly={};self.cross={};self.raw={}
        for h in range(16):
            for c in 'S'+T.CMDS:
                footprint,readers,required=template(h,c)
                inside=direct=valid=dm;veto=touched=low=0
                for x,y in required:
                    inside &= pull(dm,x,y)
                    direct &= pull(meas,x,y)
                    valid &= pull(support,x,y)
                    veto |= pull(blocked,x,y)
                wholly=dm
                for x,y in footprint:
                    q=pull(un,x,y);touched|=q;wholly&=q
                scored=okay=possible=scorable=dm
                for key in readers:
                    x,y,k,g=key
                    low |= pull(risks[k,g],x,y)
                    both=pull(zone,x,y)&pull(zone,*centre(key))
                    e=pull(ev,x,y);s=pull(sc,x,y)
                    scored &= e;scorable &= s
                    okay &= e | (both&~s)
                    possible &= s | both
                row=partition(dm,inside,veto,low,valid,direct,scored,okay,possible,scorable)
                need(sum(z.bit_count() for z in row.values())==N*N,'classification denominator')
                self.rows[h,c]=row;self.raw[h,c]=(veto&dm,low&dm)
                self.touch[h,c]=touched&dm;self.wholly[h,c]=wholly
                dx,dy,_=offsets(h,c)
                self.cross[h,c]=cross_mask(self.low,dm,dx,dy) if c in 'FR' else 0
        self.tables={}
        for level in LEVELS:
            values={k:layer(r,level) for k,r in self.rows.items()}
            # Neither endpoint is allowed to borrow a stop.
            for (h,c),mask in values.items():
                if c=='S':continue
                x,y,h2=offsets(h,c)
                need(not mask&~(values[h,'S']&pull(values[h2,'S'],x,y)),'inconsistent endpoints')
            self.tables[level]=values

    def flag(self,xy):
        i,j=xy[0]-self.low[0],xy[1]-self.low[1]
        return (1<<(j*PITCH+i)) if 0<=i<N and 0<=j<N else 0

    def ok(self,v,c,level):
        return bool(self.tables[level][v[2],c]&self.flag(v))

    def category(self,v,c):
        bit=self.flag(v)
        return next((name for name,z in self.rows[v[2],c].items() if z&bit),'outside')

    def count(self):
        ans={}
        for kind,commands in [('stop','S'),('atom',T.CMDS)]:
            ix=[(h,c) for h in range(16) for c in commands]
            ans[kind]={}
            for tag in CATEGORIES:
                rows=[(k,self.rows[k][tag]) for k in ix]
                ans[kind][tag]=dict(total=sum(z.bit_count() for k,z in rows),
                      cross=sum((z&self.cross[k]).bit_count() for k,z in rows),
                      touch_unvisited=sum((z&self.touch[k]).bit_count() for k,z in rows),
                      wholly_unvisited=sum((z&self.wholly[k]).bit_count() for k,z in rows))
        ans['open_core']={}
        for level,values in self.tables.items():
            all_open=self.dm
            for z in values.values():all_open&=z
            ans['open_core'][level]=all_open.bit_count()
        return ans

    def frontier(self,category,h,c,unvisited):
        rows=self.rows[h,c][category]&self.cross[h,c]
        if unvisited=='touch':rows&=self.touch[h,c]
        if unvisited=='whole':rows&=self.wholly[h,c]
        return positions(self.low,rows)

