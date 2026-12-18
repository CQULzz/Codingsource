"""No counterfactual rays. Check only the indexed, delivered hits of one signed packet."""
import math, struct
from bisect import bisect_left
from research.sim.s02.p56.port56 import T,Z,need,_end
from research.sim.s02.p57.geometry57 import pose

def cuts(start,eff):
    time=0; entries=[]; ts=[]; p=pose(start)
    for stop,d,a in eff:
        need(type(stop) is int and time<stop<=T and math.isfinite(d+a) and not (d and a),'cut')
        ts.append(stop)
        entries.append((p,time,stop,d,a))
        time=stop
        p,_=_end(p,0,((stop,d,a),))
    need(time==T,'cut horizon')
    return ts,entries

def where(plan,t):
    need(type(t) is int and 0<=t<T,'firing offset')
    ts,entries=plan
    (x,y,h),left,right,ds,da=entries[bisect_left(ts,t)]
    f=(t-left)/(right-left)
    return x+ds*f*math.cos(h),y+ds*f*math.sin(h),math.remainder(h+da*f,math.tau)

def transform(p,row,d):
    x,y,h=p;ox,oy,oz,dx,dy,dz=row
    c=math.cos(h);s=math.sin(h)
    a=c*ox-s*oy+x;b=s*ox+c*oy+y;r=oz+Z
    return struct.pack('<6f',a,b,r,a+(c*dx-s*dy)*d,b+(s*dx+c*dy)*d,r+dz*d)

def table(blob):
    need(len(blob)==48845*56,'table size')
    prev=offset=-1;out={}
    for beam,t,*v in struct.iter_unpack('<II6d',blob):
        need(prev<beam<57600 and offset<t<T and all(map(math.isfinite,v)),'calibration order')
        out[beam]=(t,tuple(v));prev,offset=beam,t
    return out

def verify(data,rays,start,eff):
    plan=cuts(start,eff);prev=last=-1; n=0
    for x,y,z,k,t,a,b,c,d in struct.iter_unpack('<3fII3fd',data):
        need(k in rays and prev<k and last<t and .2<=d<=15 and t==rays[k][0],'beam id/clock/range')
        need(transform(where(plan,t),rays[k][1],d)==struct.pack('<6f',a,b,c,x,y,z),
             'rolling origin or endpoint')
        n+=1;prev,last=k,t
    need(0<n<=48845,'return count')
    return n
