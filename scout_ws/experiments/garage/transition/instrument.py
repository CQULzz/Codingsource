"""Derive an isolated CPU test and plugin translation unit from pinned Garage originals."""
from pathlib import Path
import hashlib
import difflib
import sys
ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent
SRC = ROOT/'.build/source'
EXPECTED = {
    'world.cpp':'c16eb33eeb393d8bef1c54bd49c8fe57b60318bc9828d1605263bcaaded5cff9',
    'contact_test.cpp':'0b2e3c07cfd7e9ceb3dd1eaba796b91fbf57953724623125513f9813039b859c',
    'contact.hpp':'50a0c55bbebaae3c16862bb7bb9db81c656e571a5682c2109990d0515d2bcddb',
    'bridge.hpp':'2bfc083ca4f699f82024c09012baf16e6b33e4ab77b1e81a9b77013fa2550122',
    'ros_port.cpp':'f5593fb9c95d96b34ec26d7e49a9fde4eb063e799e368e4d6d12f2538604e94d',
    '.build/laser.o':'0eca30f06b22d41a60b60fab8a91cb5d7357b86e3e6fe290a98175d0d98bc57b',
    'CMakeLists.txt':'e4c988d3899505d395b2300c3d7d42e5ff5fc6347b985b11cbeecd4b6a969429'
}

def old(name):
    data=(BASE/name).read_bytes()
    if hashlib.sha256(data).hexdigest()!=EXPECTED[name]:
        raise ValueError('base source changed: '+name)
    return data

def edit(text,needle,new,count=1):
    if text.count(needle)!=count:
        raise ValueError('source anchor changed: '+needle)
    return text.replace(needle,new)

def unit():
    s=old('contact_test.cpp').decode()
    s=edit(s,'#include "contact.hpp"','#include "contact.hpp"\n#include "trace.hpp"')
    s=edit(s,'    Pose p=flat;', '''    Pose p=flat;
    Trace trace(10);trace.open_exclusive();trace.put(0,0,p);
    I step=0;
    auto recorded=[&](Pose prior,double d,double a){
      if(step%100==0)trace.put(1,step*1000000,prior,100*d,100*a);
      const auto measured=fit.advance(prior,d,a);
      trace.put(2,++step*1000000,measured);
      if(step%100==0)trace.put(3,step*1000000,measured);
      return measured;
    };''')
    return edit(s,'p=fit.advance(p,','p=recorded(p,',4)

def plugin():
    s=old('world.cpp').decode()
    s=edit(s,'#include "contact.hpp"','#include "contact.hpp"\n#include "trace.hpp"')
    s=edit(s,' std::array<Pose,101> measured;', ' std::array<Pose,101> measured;\n Trace trace;')
    s=edit(s,'   laser=scout_gpu_open(','''   trace.open_exclusive();
   trace.put(0,0,pose(robot->WorldPose()));
   laser=scout_gpu_open(''')
    s=edit(s,'      measured[++samples]=pose(physical);','''      measured[++samples]=pose(physical);
      trace.put(2,active.now+delta,measured[samples]);''')
    s=edit(s,'    world->Step(100);','''    trace.put(1,o.now,o.start,o.legs.front().d,o.legs.front().a);
    world->Step(100);''')
    s=edit(s,'    return out;','''    trace.put(3,out.now,out.end);
    return out;''')
    return edit(s,'bridge=Bridge::create([this](Order order){return step(order);});',
        '''bridge=Bridge::create([this](Order order){
       try{return step(order);}
       catch(const std::exception& ex){
         std::fprintf(stderr,"SCOUT_TRANSITION_FAULT command_ns=%lld last_ms=%d reason=%s\\n",
                      (long long)order.now,samples,ex.what());
         throw;
       }
     });''')

def write(root,unit_only=False):
    root.mkdir(exist_ok=True,parents=True)
    names=['contact.hpp','bridge.hpp','contact_test.cpp']
    files={k:old(k) for k in names}
    files['contact_test.cpp']=unit().encode()
    files['trace.hpp']=(ROOT/'trace.hpp').read_bytes()
    if not unit_only:
        files['world.cpp']=plugin().encode()
        files['ros_port.cpp']=old('ros_port.cpp')
        files['laser.o']=old('.build/laser.o')
        s=old('CMakeLists.txt').decode()
        begin=s.index('add_custom_command(OUTPUT')
        end=s.index('add_library(garage_aede SHARED',begin)
        # No CUDA compilation or device access. Link the frozen laser object unchanged.
        files['CMakeLists.txt']=(s[:begin]+s[end:]).replace('${CMAKE_CURRENT_BINARY_DIR}/laser.o','${CMAKE_CURRENT_SOURCE_DIR}/laser.o').encode()
    for key,b in files.items():
        p=root/key
        if not p.exists() or p.read_bytes()!=b:p.write_bytes(b)
    patch=''.join(''.join(difflib.unified_diff(old(k).decode().splitlines(True),v.decode().splitlines(True),fromfile=k,tofile='isolated/'+k))
                  for k,v in files.items() if k in ('contact_test.cpp','world.cpp','CMakeLists.txt'))
    (root/'observer.patch').write_text(patch)
if __name__=='__main__':
    write(SRC,unit_only='--unit-only' in sys.argv[1:])
