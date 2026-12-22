// Single-process, CPU-only rigid-body experiment. No ROS, Gazebo server or SDF loader.
#include <gazebo/ode/ode.h>
#include <gazebo/ode/collision_trimesh.h>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <vector>
#include <cstdio>
namespace {
using V=Eigen::Vector3d;
using Q=Eigen::Quaterniond;
using Mat=Eigen::Matrix3d;
static_assert(sizeof(dReal)==8 && sizeof(dTriIndex)==4);
V vec(const double *p) {return {p[0],p[1],p[2]};}
Q quat(dBodyID b) {auto p=dBodyGetQuaternion(b);return Q(p[0],p[1],p[2],p[3]);}
void need(bool b,const char* s){if(!b)throw std::runtime_error(s);}
constexpr int N=16;
struct World {
 dWorldID w=dWorldCreate();
 dJointGroupID contacts=dJointGroupCreate(0);
 dTriMeshDataID data=nullptr;
 std::vector<dTriIndex> indices;
 dGeomID floor=nullptr,geom[5]={};
 dBodyID body[5]={};
 dJointID hinge[4]={};
 dJointFeedback motor[4]={},reaction[5][N]={};
 dContact patch[5][N]={};
 int count[5]={};
 V axis[4];
 double rate[4],speed[4];
 World(){
   dWorldSetGravity(w,0,0,-9.81);
   dWorldSetIslandThreads(w,0);dWorldSetQuickStepThreads(w,0);
   dWorldSetQuickStepThreadPositionCorrection(w,false);
   dWorldSetQuickStepNumChunks(w,1);
   dWorldSetQuickStepNumIterations(w,120);dWorldSetQuickStepExtraFrictionIterations(w,0);
   dWorldSetQuickStepWarmStartFactor(w,0); dWorldSetQuickStepW(w,1.);
   dWorldSetQuickStepInertiaRatioReduction(w,false);
   dWorldSetQuickStepFrictionModel(w,pyramid_friction);
   dWorldSetAutoDisableFlag(w,0);dWorldSetERP(w,.2);dWorldSetCFM(w,1e-7);
   // The global cap in this branch also clips hinge motor rows.
   dWorldSetContactSurfaceLayer(w,0.);
 }
 void terrain(const double *xyz,int n){
   if(!n){floor=dCreatePlane(0,0.,0.,1.,0.);return;}
   need(n==84313,"unexpected mesh");
   data=dGeomTriMeshDataCreate();
   indices.resize(3*n);std::iota(indices.begin(),indices.end(),0);
   dGeomTriMeshDataBuildDouble(data,xyz,3*sizeof(double),3*n,indices.data(),3*n,3*sizeof(dTriIndex));
   floor=dCreateTriMesh(0,data,nullptr,nullptr,nullptr);
 }
 void initial(const double *cfg,const double *s){
   const V start=vec(s);
   const Q rot(s[3],s[4],s[5],s[6]);
   const V base=start+rot*V(0,0,cfg[7])+V(0,0,.015);
   // A body is placed only here, before any integrator step.
   for(int i=0;i<5;i++){
     dBodyID b=body[i]=dBodyCreate(w);
     dBodySetMinDepth(b,0.); dBodySetMaxVel(b,.1);
     const double *f=i?cfg+8+(i-1)*10:cfg;
     dMass m; dMassSetParameters(&m,f[0],0,0,0,f[1],f[2],f[3],0,0,0);
     need(dMassCheck(&m),"invalid inertia"); dBodySetMass(b,&m);
     const V loc=i?base+rot*vec(f+4):base;
     Q orientation=rot;
     if(i)orientation=rot*Eigen::AngleAxisd(f[9],V::UnitX());
     dQuaternion q={orientation.w(),orientation.x(),orientation.y(),orientation.z()};
     dBodySetPosition(b,loc.x(),loc.y(),loc.z());dBodySetQuaternion(b,q);
     geom[i]=i?dCreateCylinder(0,f[7],f[8]):dCreateBox(0,f[4],f[5],f[6]);
     dGeomSetBody(geom[i],b);
     if(i){
       dMatrix3 r;dRFromAxisAndAngle(r,1,0,0,cfg[48]);dGeomSetOffsetRotation(geom[i],r);
       dJointID h=hinge[i-1]=dJointCreateHinge(w,0);
       dJointAttach(h,b,body[0]);dJointSetHingeAnchor(h,loc.x(),loc.y(),loc.z());
       V a=rot*V::UnitY();dJointSetHingeAxis(h,a.x(),a.y(),a.z());
       dJointSetHingeParam(h,dParamFMax,cfg[49]);
       dJointSetFeedback(h,&motor[i-1]);
     }
   }
 }
 void collide(const double *friction){
   for(int i=0;i<5;i++){
     count[i]=dCollide(geom[i],floor,N,&patch[i][0].geom,sizeof(dContact));
     for(int j=0;j<count[i];j++){
       auto &c=patch[i][j];const V normal=vec(c.geom.normal);
       need(c.geom.g1==geom[i] && c.geom.g2==floor && std::abs(normal.squaredNorm()-1)<1e-5,
            "invalid contact convention");
       c.surface={}; c.surface.mode=dContactApprox1;
       c.surface.mu=i?friction[0]:.8;
       if(i){
         V lateral=axis[i-1]-normal.dot(axis[i-1])*normal;
         if(lateral.squaredNorm()<1e-12)lateral=normal.unitOrthogonal();
         lateral.normalize();
         for(int a=0;a<3;a++)c.fdir1[a]=lateral[a];
         c.surface.mode|=dContactMu2|dContactFDir1|dContactSlip1|dContactSlip2;
         c.surface.mu2=friction[1]; c.surface.slip1=friction[2];c.surface.slip2=friction[3];
       }
       auto h=dJointCreateContact(w,contacts,&c);
       dJointAttach(h,body[i],nullptr);reaction[i][j]={}; dJointSetFeedback(h,&reaction[i][j]);
     }
   }
 }
 ~World(){
   dJointGroupDestroy(contacts);
   for(auto g:geom)if(g)dGeomDestroy(g);
   if(floor)dGeomDestroy(floor);
   if(data)dGeomTriMeshDataDestroy(data);
   dWorldDestroy(w);
 }
};
double clamp(double x,double limit){return std::clamp(x,-limit,limit);}
void emit(double*& row,const V &v){for(int j=0;j<3;j++)*row++=v[j];}
}
// cfg from checked source XML. s = tread x y z quaternion wxyz, heading sign, gear, distance, hold.
// Emit one row per solved step. Contact positions and hinge axes are sampled before integration.
extern "C" int simulate(const double* mesh,int n,const double* cfg,const double* s,const double* f,
                         int hz,int ticks,double* output,int columns){
  try {
   need(hz>=240 && ticks>0 && columns==100,"bad recorder dimensions");
   dRandSetSeed(12345);
   World w;w.terrain(mesh,n);w.initial(cfg,s);
   const double dt=1./hz,heading=s[7],gear=s[8],travel=heading*gear;
   const double yaw0=heading*M_PI/2,dist=s[9];
   double v=0.,yaw_rate=0.;bool crossed=false;
   for(int tick=0;tick<ticks;tick++){
     const double t=tick*dt;
     const Mat start_rot=quat(w.body[0]).toRotationMatrix();
     const V here=vec(dBodyGetPosition(w.body[0]))-start_rot.col(2)*cfg[7];
     const double progress=(here.y()-s[1])*travel;
     const double lateral=-heading*(here.x()-s[0]);
     const double yaw=atan2(start_rot(1,0),start_rot(0,0));
     const double error=std::remainder(yaw0-yaw,2*M_PI);
     need(std::isfinite(progress+lateral+error),"non-finite state");
     if(progress>=dist)crossed=true;
     bool moving=t>=2 && t<16 && !crossed && !s[10];
     double command=moving?.2*gear:0.;
     v+=clamp(command-v,.5*dt);
     const double requested=moving?clamp(1.5*error-gear*.8*lateral,.35):0.;
     yaw_rate+=clamp(requested-yaw_rate,dt);
     for(int i=0;i<4;i++){
       auto h=w.hinge[i]; dVector3 a; dJointGetHingeAxis(h,a);w.axis[i]=vec(a);
       w.rate[i]=dJointGetHingeAngleRate(h);
       const double *wheel=cfg+8+i*10;
       w.speed[i]=clamp((v-yaw_rate*wheel[5])/wheel[7],cfg[50]);
       dJointSetHingeParam(h,dParamVel,w.speed[i]);w.motor[i]={};
     }
     w.collide(f);
     need(dWorldQuickStep(w.w,dt)!=0,"ODE integration failed");
     auto b=w.body[0];const Q q=quat(b);const Mat rot=q.toRotationMatrix();
     const V pos=vec(dBodyGetPosition(b)),foot=pos-rot.col(2)*cfg[7];
     double *begin=output+tick*columns,*row=begin;
     *row++=(tick+1)*dt;emit(row,pos);*row++=q.w();*row++=q.x();*row++=q.y();*row++=q.z();
     *row++=atan2(rot(2,1),rot(2,2));*row++=atan2(-rot(2,0),hypot(rot(2,1),rot(2,2)));
     *row++=atan2(rot(1,0),rot(0,0));emit(row,foot);emit(row,vec(dBodyGetLinearVel(b)));
     emit(row,vec(dBodyGetAngularVel(b)));*row++=v;*row++=yaw_rate;*row++=moving;*row++=crossed;
     for(int i=0;i<5;i++){
       double force=0,depth=0,sideforce=0,slong=0,slat=0;
       for(int j=0;j<w.count[i];j++){
         auto &c=w.patch[i][j];V normal=vec(c.geom.normal);
         const double load=std::max(0.,normal.dot(vec(w.reaction[i][j].f1)));
         force+=load;
         depth=std::max(depth,double(c.geom.depth));
         if(normal.z()<.7)sideforce+=load;
         if(i){
           dVector3 pointvel;const auto *p=c.geom.pos;
           dBodyGetPointVel(w.body[i],p[0],p[1],p[2],pointvel);
           const V lat=vec(c.fdir1),fw=lat.cross(normal);
           slong+=load*vec(pointvel).dot(fw);slat+=load*vec(pointvel).dot(lat);
         }
       }
       *row++=w.count[i];*row++=force;*row++=depth;*row++=sideforce;
       if(i){
         auto h=w.hinge[i-1];
         const double torque=vec(w.motor[i-1].t1).dot(w.axis[i-1]);
         *row++=w.speed[i-1];*row++=w.rate[i-1];*row++=dJointGetHingeAngleRate(h);*row++=torque;
         *row++=force>1.?slong/force:NAN;*row++=force>1.?slat/force:NAN;
         emit(row,vec(dBodyGetPosition(w.body[i])));
         dVector3 axis;dJointGetHingeAxis(h,axis);emit(row,vec(axis));
         *row++=dJointGetHingeAngle(h);*row++=w.axis[i-1].dot(rot.col(1));
       }
     }
     need(row-begin==columns,"recorder mismatch");
     dJointGroupEmpty(w.contacts);
   }
   return 0;
  }catch(const std::exception &e){std::fprintf(stderr,"ODE reference: %s\n",e.what());return 1;}
}
extern "C" int init_reference(){return dInitODE2(0) && dAllocateODEDataForThread(dAllocateMaskAll);}
extern "C" void close_reference(){dCloseODE();}
