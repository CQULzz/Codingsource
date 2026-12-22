#!/usr/bin/env python3
"""Build a resumable 100 ms wrapper, preserving the original ODE kernel byte for byte."""
import hashlib
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent
OUT=HERE.parent/'.build/ode'
LIB=OUT/'libgarage_turn.so'
CPP=OUT/'turn.cpp'
PREV='fe7cadbe11ba3413070ee66903e4b9d052d9da8a7bc9b3e3126c05aa9cbb9e11'


def generate():
    source=(HERE/'dynamics.cpp').read_bytes()
    if hashlib.sha256(source).hexdigest()!=PREV:
        raise RuntimeError('unapproved physical kernel')
    s=source.decode()
    world=s[:s.index('// cfg from checked')]
    solve=s[s.index('     for(int i=0;i<4;i++){\n       auto h=w.hinge'):s.index('     dJointGroupEmpty(w.contacts);')+len('     dJointGroupEmpty(w.contacts);')]
    assert solve.count('dWorldQuickStep(')==1 and 'dBodySet' not in solve
    linked=world+r'''
struct Rig {
  World w;
  double v=0.,yaw_rate=0.;
  int index=0;
};
extern "C" void* create_turn(const double* mesh,int n,const double* cfg,const double* s) {
  Rig *p=nullptr;
  try {
    dRandSetSeed(12345);
    p=new Rig;
    p->w.terrain(mesh,n);
    p->w.initial(cfg,s);
    return p;
  } catch (...) {delete p;return nullptr;}
}
extern "C" void destroy_turn(void *ptr){delete static_cast<Rig*>(ptr);}
extern "C" int advance_turn(void* ptr,const double* cfg,const double* f,
        double command,double requested,int moving,int crossed,double* output){
  try {
    constexpr int columns=100;
    constexpr double dt=1./240.;
    need(std::isfinite(command) && std::isfinite(requested),"non-finite request");
    command=clamp(command,.5);
    requested=clamp(requested,.5);
    Rig &rig=*static_cast<Rig*>(ptr);
    World &w=rig.w;
    double &v=rig.v,&yaw_rate=rig.yaw_rate;
    for(int tick=0;tick<24;tick++){
     v+=clamp(command-v,.5*dt);
     yaw_rate+=clamp(requested-yaw_rate,dt);
''' +solve+r'''
     begin[0]=(++rig.index)*dt;
    }
    return 0;
  } catch(const std::exception &e){std::fprintf(stderr,"turn step: %s\n",e.what());return 1;}
}
''' +s[s.index('extern "C" int init_reference'):]
    assert linked.count('dBodySetPosition(')==1 and linked.count('dBodySetQuaternion(')==1
    assert all(x not in linked for x in ('dBodySetLinearVel','dBodySetAngularVel','dBodyAddForce','dBodyAddTorque'))
    return linked


if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    CPP.write_text(generate())
    root=Path('/mnt/data/lzz/Orin/workspace/sim_arm64')
    prefix=root/'prefix/lib'
    syslib=root/'sysroot/usr/lib/aarch64-linux-gnu'
    subprocess.run(['/usr/bin/nice','-n','15','/usr/bin/g++','-std=c++17','-O1','-Wall','-Wextra','-fPIC',
        '-shared','-ffp-contract=off','-fno-fast-math','-isystem','/usr/include/eigen3','-isystem',
        str(root/'prefix/include/gazebo-11'),str(CPP),'-L'+str(prefix),
        f'-Wl,-z,defs,--disable-new-dtags,-rpath,{prefix}:{syslib}','-lgazebo_ode','-o',str(LIB)],check=True)
    print(LIB,hashlib.sha256(LIB.read_bytes()).hexdigest())
