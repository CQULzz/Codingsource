"""Private checks, no synthetic frames or certificates. P106 signed public types only."""
from hashlib import sha256
from struct import iter_unpack
from math import isfinite
import re
from ..t119 import contract119 as C
from research.sim.s02.p106 import native106 as P
need=C.need
MODE='BV-native-CuPy-row-origins-HT8/1'
FORMAT=P.FORMAT
W=P.W

def release120(cupy_version,torch_version):
    # Match the repository bounds for public final versions and local build tags.
    # Pre-releases or nonstandard vendor ABIs require a separate deployment review.
    for version,major,minor in ((cupy_version,12,None),(torch_version,2,4)):
        m=re.fullmatch(r'(\d+)\.(\d+)\.(\d+)(?:\.post\d+)?(?:\+[0-9A-Za-z._-]+)?',version)
        need(m is not None and int(m[1])==major and (minor is None or int(m[2])==minor),
             'unsupported or unreviewed GPU release')

def dims(count,body,fmt,h):
    need(type(count) is int and 1<=count<=48845 and type(body) is bytes and
         len(body)==40*count and fmt==FORMAT and sha256(body).hexdigest()==C.pin(h),'raw row ABI')

def row(last,tprev,beam,off,p,o,d):
    need(type(beam) is type(off) is int and last<beam<57600 and tprev<off<C.T and
         len(p)==len(o)==3 and all(type(a) is float and isfinite(a) for a in (*p,*o))
         and type(d) is float and .2<=d<=15.,'slot, firing or registration')
    return beam,off

def check_batch(batch,scope,index,old):
    need(type(batch) is P.MapInput106 and batch.generation==scope.generation and
         type(batch.index) is int and batch.index==index and 0<=index<3 and
         type(batch.begin_ns) is type(batch.end_ns) is int and batch.begin_ns==C.T*index and
         batch.end_ns==C.T*(index+1) and batch.body_z==W.Z,'generation or stamp')
    need((batch.previous_version,batch.previous_state)==
         ((None,scope.pristine) if not index else (old.version,old.state)),'foreign parent')
    C.pin(batch.source)
    dims(batch.count,batch.rows,batch.format,batch.cloud_sha)
    k=t=-1
    for x,y,z,b,time,a,c,e,d in iter_unpack('<3fII3fd',batch.rows):
        k,t=row(k,t,b,time,(x,y,z),(a,c,e),d)
    need(type(batch.start_gear) is type(batch.gear) is int and
         batch.start_gear in (0,-1,1) and batch.gear in (0,-1,1),'gears')
    for pose in (batch.start_pose,batch.end_pose,batch.entity_pose):
        need(type(pose) is tuple and len(pose)==3 and all(isfinite(a) for a in pose),'pose')
    if index==0:
        need(batch.start_pose==batch.end_pose==P.ROOT and batch.start_gear==batch.gear==0 and
             batch.effective==W.REST,'nonstationary first scan')
    else:
        need(any(d or a for _,d,a in batch.effective),'no extra rest')
    end,gear=W._end(batch.start_pose,batch.start_gear,batch.effective)
    for a,b in ((end,batch.end_pose),(end,batch.entity_pose),(batch.entity_pose,batch.end_pose)):
        W._match(a,b)
    need(batch.gear==gear,'physical gear')

def projection(page):
    """For a separate N125 mathematical consumer, never an authorization."""
    need(type(page) is C.Page and not page.terminal,'unavailable page')
    m=page.material
    need(tuple(page.vectors)==page.windows and set(page.windows)<=m.scorable and
         page.risk==m.history|C.low_bits(page.vectors),'not original delivery')
    return (m.binding[0][2],m.root,m.binding[6][2],m.low,m.direct,m.unvisited,
            m.visited,m.veto,page.risk,m.scorable,dict(page.vectors))
