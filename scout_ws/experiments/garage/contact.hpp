// Simulation only. AEDE-style local ground fit from the Scout tyre footprint.
// surface_* are provided by the archived BVH (bvh.cu includes raycast.cpp).
#pragma once
#include "bridge.hpp"
#include <algorithm>
#include <array>
#include <Eigen/Core>
#include <Eigen/Geometry>

extern "C" {
void* surface_build(const double*,int);
void surface_free(void*);
void surface_cast(void*,const double*,int,const double*,int,double,double,double*,int*);
}

namespace scout_lab {
using Vec3=Eigen::Vector3d;
using Rot=Eigen::Matrix3d;

inline Rot basis(const Pose& p){
  const double cy=cos(p.yaw),sy=sin(p.yaw),cp=cos(p.pitch),sp=sin(p.pitch),
               cr=cos(p.roll),sr=sin(p.roll);
  Rot r;
  r << cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr,
       sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr,
       -sp,cp*sr,cp*cr;
  return r;
}
inline Vec3 pos(const Pose& p){return {p.x,p.y,p.z};}
inline Pose between(const Pose& a,const Pose& b,double f){
  return {a.x+f*(b.x-a.x),a.y+f*(b.y-a.y),a.z+f*(b.z-a.z),
          a.yaw+f*std::remainder(b.yaw-a.yaw,2*PI),
          a.roll+f*(b.roll-a.roll),a.pitch+f*(b.pitch-a.pitch)};
}

struct Limits {
  double pitch=25*PI/180,roll=20*PI/180,residual=.02;
};
class Contact {
  void* mesh=nullptr;
  std::vector<double> up;
  Limits limits;
 public:
  Contact(const std::vector<double>& tris,Limits cfg):limits(cfg){
    check(!tris.empty() && tris.size()%9==0,"bad support mesh");
    check(cfg.pitch>0 && cfg.pitch<PI/2 && cfg.roll>0 && cfg.roll<PI/2 &&
          cfg.residual>0 && cfg.residual<=.03,"invalid contact limits");
    for(size_t i=0;i<tris.size();i+=9){
      Eigen::Map<const Vec3> a(&tris[i]),b(&tris[i+3]),c(&tris[i+6]);
      Vec3 n=(b-a).cross(c-a);
      up.push_back(n.norm()>1e-14?n.z()/n.norm():0.);
    }
    mesh=surface_build(tris.data(),int(up.size()));
    check(mesh,"support BVH unavailable");
  }
  ~Contact(){surface_free(mesh);}
  Contact(const Contact&)=delete;
  Contact& operator=(const Contact&)=delete;

  Pose settle(Pose p)const{
    // Downward columns stay near the current floor. Never search the next deck.
    // Probe three tread positions on each of the four original wheels.
    constexpr int count=12;
    double o[3*count],d[3*count]={},dist[count];int id[count];
    for(int iter=0;iter<6;++iter){
      const Rot r=basis(p);int j=0;
      for(double ax:{-.249,.249})for(double wheel:{-.29153,.29153})
        for(double lateral:{-.11653/2.,0.,.11653/2.}){
          const Vec3 v=pos(p)+r*Vec3(ax,wheel+lateral,0.);
          o[j]=v.x();o[j+1]=v.y();o[j+2]=v.z()+.15;d[j+2]=-1.;j+=3;
        }
      surface_cast(mesh,o,3,d,count,0.,.30,dist,id);
      // The contact samples are symmetric about the tread origin, so the
      // plane intercept is their mean. Fit both map-axis gradients together.
      double zz=0,xx=0,xy=0,yy=0,xz=0,yz=0;
      for(int k=0;k<count;k++){
        check(id[k]>=0 && up.at(id[k])>.7 && std::isfinite(dist[k]),"missing upward tyre support on this deck");
        double x=o[3*k]-p.x,y=o[3*k+1]-p.y,z=o[3*k+2]-dist[k]-p.z;
        zz+=z;xx+=x*x;yy+=y*y;xy+=x*y;xz+=x*z;yz+=y*z;
      }
      const double det=xx*yy-xy*xy;
      check(det>1.e-8,"singular support plane");
      const double gx=(yy*xz-xy*yz)/det,gy=(xx*yz-xy*xz)/det;
      const double f=gx*cos(p.yaw)+gy*sin(p.yaw),l=-gx*sin(p.yaw)+gy*cos(p.yaw);
      const double pitch=-atan(f),roll=atan2(l,hypot(1.,f)),dz=zz/count;
      check(std::abs(pitch)<=limits.pitch && std::abs(roll)<=limits.roll,"contact inclination limit");
      const bool stable=std::max({std::abs(p.pitch-pitch),std::abs(p.roll-roll),std::abs(dz)})<1e-8;
      p.z+=dz;p.roll=roll;p.pitch=pitch;
      if(stable){
        for(int k=0;k<count;k++){
          double err=o[3*k+2]-dist[k]-p.z-gx*(o[3*k]-p.x)-gy*(o[3*k+1]-p.y);
          check(std::abs(err)<=limits.residual,"uneven tyre support");
        }
        return p;
      }
    }
    throw std::runtime_error("failed to settle tyre contacts");
  }
  Pose advance(Pose prev,double distance,double angle)const{
    check(std::abs(distance)<=.00100001 && std::abs(angle)<=.001571 &&
          (angle==0.||distance==0.),"invalid 1 ms command");
    if(distance==0 && angle==0)return prev;
    const Vec3 next=pos(prev)+distance*basis(prev).col(0);
    Pose p=prev;p.x=next.x();p.y=next.y();p.z=next.z();p.yaw=std::remainder(p.yaw+angle,2*PI);
    p=settle(p);
    check(std::abs(p.z-prev.z)<.003 && std::abs(p.roll-prev.roll)<.01 &&
          std::abs(p.pitch-prev.pitch)<.01,"discontinuous contact");
    return p;
  }
};
}
