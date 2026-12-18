"""BS1 trusted private bytes, original occurrence custody and durable read-back."""
import hashlib
import math
import os
import struct
from pathlib import Path
from time import monotonic_ns
from .physical69 import require, blob, pin, name, same, fields, w, T


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def typed(x):
    """Preserve Python DTO types, original iteration order and signed binary64.
    Reject unknown types, including repr-based fallbacks and lossy array projections.
    """
    t=type(x)
    if t is float:
        require(math.isfinite(x),'nonfinite')
        return ['d',struct.pack('>d',x).hex()]
    if x is None or t in (bool,int,str):
        return [t.__name__,x]
    if t is bytes:
        return ['b',x.hex()]
    if t in (tuple,list):
        return [t.__name__,[typed(v) for v in x]]
    if t is dict:
        return ['m',[[typed(k),typed(v)] for k,v in x.items()]]
    if t.__module__=='research.terrain.s02.t78.windows78' and t.__name__ in ('Request','Binding'):
        from research.terrain.s02.t78.windows78 import Request, Binding
        from dataclasses import fields as descriptors
        require(t in (Request,Binding),'foreign request type')
        return [t.__name__,[[f.name,typed(getattr(x,f.name))] for f in descriptors(x)]]
    if t in (set,frozenset):
        return [t.__name__,sorted((typed(v) for v in x),key=blob)]
    raise TypeError('unsupported exact DTO '+t.__name__)


def encoded(obj):
    return blob(typed(obj))


def exact_value(a,b,why):
    require(encoded(a)==encoded(b),why)


def put(directory,name_,raw):
    """Only inside the externally protected private directory. No replacement."""
    base=Path(directory)
    require(type(raw) is bytes and raw and base.is_absolute() and
            base.resolve(strict=True)==base and Path(name_).name==name_
            and name_ not in ('.','..'),'unsafe artifact')
    fd=os.open(base,os.O_RDONLY|os.O_DIRECTORY|os.O_NOFOLLOW|os.O_CLOEXEC)
    try:
        flags=os.O_NOFOLLOW|os.O_CLOEXEC
        with os.fdopen(os.open(name_,os.O_WRONLY|os.O_CREAT|os.O_EXCL|flags,0o600,
                               dir_fd=fd),'wb') as f:
            require(f.write(raw)==len(raw),'incomplete write')
            f.flush()
            os.fsync(f.fileno())
            old=os.fstat(f.fileno())
        os.fsync(fd)
        with os.fdopen(os.open(name_,os.O_RDONLY|flags,dir_fd=fd),'rb') as f:
            new=os.fstat(f.fileno())
            require((old.st_dev,old.st_ino,old.st_nlink)==(new.st_dev,new.st_ino,1)
                    and new.st_nlink==1 and f.read(len(raw)+1)==raw,'different bytes')
        require(os.path.samestat(os.fstat(fd),os.stat(base,follow_symlinks=False)),'moved root')
        return sha(raw)
    finally:
        os.close(fd)


class Journal:
    def __init__(self, directory, scope, guard):
        self.base=Path(directory)
        self.scope=encoded(scope)
        self.parent=sha(self.scope)
        self.serial=0
        self.guard=guard
        self.broken=False

    def append(self, kind, i, value):
        require(not self.broken and type(i) is int and i in (0,1,2),'journal state')
        self.broken=True
        self.guard()
        raw=encoded(('BS1.P69',self.scope,self.serial,self.parent,name(kind),i,
                     monotonic_ns(),value))
        seal=put(self.base,'ev%04d.bin'%self.serial,raw)
        self.serial+=1
        self.parent=seal
        self.guard()
        self.broken=False
        return seal


def quote_bytes(scope,epoch,source_index,row):
    require(type(source_index) is int and source_index>=0,'source index')
    return encoded(('BS1/quote',scope,epoch,source_index,row))


def order_key(scope,i,parent,token,parts,stamp,deadline,permit,cut):
    return w.digest(['BS1/order',scope,i,parent,token,parts,stamp,deadline,permit,cut])


def first_check(first, raw, root):
    same(first['start'],root,'quoted root')
    eff=w.wire_parts(raw)
    same(first['effective'],eff,'unrealizable control')
    # N92 stores the unwrapped I98 cut and a separate navigation cut.
    x,y,h,g=root
    for _,d,a in eff:
        x,y,h=x+d*math.cos(h),y+d*math.sin(h),h+a
        if d:g=1 if d>0 else -1
    same(first['cut'],(x,y,h,g),'unattainable nominal cut')
    stop,g=w._end(root[:3],root[3],eff)
    require(max(abs(stop[0]-x),abs(stop[1]-y),abs(math.remainder(stop[2]-h,math.tau)))<2e-7,
            'wrapped physical drift')
    require(any(d or a for _,d,a in eff),'idle substitution')
    return eff


def occurrence_order(items, eligible):
    """Preserve true indices even for repeated words and rejected routes."""
    require(type(eligible) in (tuple,list),'denominator')
    ids=[]
    for idx,k in eligible:
        require(type(idx) is int and type(k) is int and idx>=0 and k>0,'cut address')
        ids.append((idx,k))
    selected=set(ids)
    require(len(set(items))==len(items) and len(selected)==len(ids) and
            [x for x in items if x in selected]==ids,'reordered or missing occurrence')
    return tuple(ids)


def word_sha(packets):
    require(packets,'empty word')
    return w.digest(tuple(tuple((t,float(ds).hex(),float(yaw).hex())
                          for t,ds,yaw in p['effective']) for p in packets))


def check_source(raw,row,j):
    """The planner owns raw. The frozen row adds only three catalogue fields."""
    require(type(j) is int and j>=0 and type(raw) is dict and type(row) is dict
            and not {'service_id','source_index','uid'}.intersection(raw),'catalogue field injection')
    expected=dict(raw,service_id=name(row['service_id']),source_index=j,uid=raw['route_id'])
    exact_value(row,expected,'not the original planner quote')
    fields(row,issued=False,authorized=False,registered=False,analysis_only=True)


def read_same(directory,filename,original):
    fd=os.open(directory,os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        with os.fdopen(os.open(filename,os.O_RDONLY|os.O_NOFOLLOW|os.O_CLOEXEC|os.O_NONBLOCK,
                               dir_fd=fd),'rb') as f:
            s=os.fstat(f.fileno())
            require(s.st_nlink==1 and s.st_size==len(original) and
                    f.read(len(original)+1)==original and
                    os.path.samestat(s,os.stat(filename,dir_fd=fd,follow_symlinks=False)),
                    'archive changed')
        return sha(original)
    finally:
        os.close(fd)
