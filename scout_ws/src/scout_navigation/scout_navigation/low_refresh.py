"""Experimental typed rolling upper bounds, no ROS or control hooks."""
from copy import deepcopy
import numpy as np
LIMIT=np.float32(.65)
WIDTH=241
TINY=np.float32(np.finfo(np.float32).tiny)
class Low(dict):
    """Keep a regular ordered mapping. Only internal merges may retain the crop."""
    __slots__=('origin','bound')
    def drop(self):
        self.origin=self.bound=None
    def __init__(self,*args,**kwargs):
        self.drop()
        super().__init__(*args,**kwargs)
    def __copy__(self):
        return type(self)(self)
    def __deepcopy__(self,memo):
        other=type(self)()
        memo[id(self)]=other
        dict.update(other,deepcopy(dict(self),memo))
        return other
    def __setitem__(self,k,v):
        self.drop()
        return dict.__setitem__(self,k,v)
    def __delitem__(self,k):
        self.drop()
        return dict.__delitem__(self,k)
    def update(self,*args,**kwargs):
        self.drop()
        return dict.update(self,*args,**kwargs)
    def clear(self):
        self.drop()
        return dict.clear(self)
    def setdefault(self,*args):
        self.drop()
        return dict.setdefault(self,*args)
    def pop(self,*args):
        self.drop()
        return dict.pop(self,*args)
    def popitem(self):
        self.drop()
        return dict.popitem(self)
    def __ior__(self,other):
        self.drop()
        return dict.__ior__(self,other)

def shift(s,xy,origin,old):
    if origin==xy:
        return old
    new=np.full_like(s,LIMIT)
    if old is not None:
        a,b=origin[0]-xy[0],origin[1]-xy[1]
        if abs(a)<WIDTH and abs(b)<WIDTH:
            # x_world=x-i implies i_old=i_new+x_old-x_new.
            new[:,max(0,-a):WIDTH-max(0,a),max(0,-b):WIDTH-max(0,b)]=old[
                :,max(0,a):WIDTH-max(0,-a),max(0,b):WIDTH-max(0,-b)]
    return new

def merge(low,x,y,s,scored):
    if type(low) is not Low or s.dtype!=np.float32 or s.shape!=(8,WIDTH,WIDTH):
        if type(low) is Low:
            low.drop()
        k,i,j=np.nonzero((s<.65)&scored[None,:,:])
        for key,value in zip(zip((x-i).tolist(),(y-j).tolist(),k.tolist()),s[k,i,j].tolist()):
            low[key]=min(value,low.get(key,1.))
        return len(k)
    xy=(x,y)
    bound=shift(s,xy,low.origin,low.bound)
    low.drop()  # exceptions leave no reusable stale bound
    mask=(s<bound)&scored[None,:,:]
    count=0
    if mask.any():
        k,i,j=np.nonzero(mask)
        values=s[k,i,j]
        for key,value in zip(zip((x-i).tolist(),(y-j).tolist(),k.tolist()),values.tolist()):
            dict.__setitem__(low,key,min(value,low.get(key,1.)))
        # Reprocess ties at zero to preserve Python min(new,old)'s signed zero.
        bound[k,i,j]=np.maximum(values,TINY)
        count=len(k)
    low.origin,low.bound=xy,bound
    return count
