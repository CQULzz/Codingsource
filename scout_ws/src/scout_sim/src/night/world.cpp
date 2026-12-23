#include "bridge.hpp"
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/common/Mesh.hh>
#include <gazebo/common/MeshManager.hh>
#include <gazebo/common/SystemPaths.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/MeshShape.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <sdf/sdf.hh>
#include <mutex>
#include <algorithm>
#include <fstream>
#include <cstdio>

extern "C" {
const char* scout_gpu_error();
void* scout_gpu_open(const double*,int,int);
void scout_gpu_close(void*);
int scout_gpu_cast(void*,const double*,int,const double*,int,double,double,double*,int*);
}
namespace scout_lab {
using namespace gazebo;
using V=ignition::math::Vector3d;
using T=ignition::math::Pose3d;
struct Ray {std::uint32_t id,offset;double o[3],d[3];};
static_assert(sizeof(Ray)==56);
static I ns(const common::Time& a){return I(a.sec)*1000000000+a.nsec;}
static Pose pose(const T& a){return {a.Pos().X(),a.Pos().Y(),a.Pos().Z(),a.Rot().Yaw()};}
static double diff(const T& a,const Pose& b){
  auto x=pose(a);
  return std::max({std::abs(b.x-x.x),std::abs(b.y-x.y),std::abs(b.z-x.z),
       std::abs(std::remainder(b.yaw-x.yaw,2.*PI)),std::abs(a.Rot().Roll()),std::abs(a.Rot().Pitch())});
}
class Helios:public WorldPlugin {
 physics::WorldPtr world;
 physics::ModelPtr robot;
 event::ConnectionPtr updater;
 std::shared_ptr<Bridge> bridge;
 std::mutex gate;
 std::string scene,beams,snapshot;
 Order active;
 bool moving=false;
 int samples=0;
 double worst=0.;
 std::string error;
 std::vector<Ray> rays;
 void* laser=nullptr;
 std::vector<double> origins,unit,raw,dist;
 std::vector<int> ids;
 public:
 ~Helios() override {bridge.reset();updater.reset();if(laser)scout_gpu_close(laser);}
 void Load(physics::WorldPtr w,sdf::ElementPtr args) override {
   world=w;scene=args->Get<std::string>("scene");
   beams=args->Get<std::string>("beams");snapshot=args->Get<std::string>("snapshot");
 }
 void geometry(){
   auto room=world->ModelByName(scene);
   check(room&&room->IsStatic()&&room->GetLinks().size()==1,"expected one static level link");
   auto cs=room->GetLinks().at(0)->GetCollisions();
   check(cs.size()==1,"expected one level mesh");
   auto shape=boost::dynamic_pointer_cast<physics::MeshShape>(cs[0]->GetShape());
   check(bool(shape),"no mesh in Gazebo");
   auto path=common::SystemPaths::Instance()->FindFileURI(shape->GetMeshURI());
   auto mesh=common::MeshManager::Instance()->Load(path);
   check(mesh!=nullptr,"mesh unavailable");
   auto a=cs[0]->WorldPose();
   auto scale=shape->Scale();std::vector<double> triangles;
   for(unsigned i=0;i<mesh->GetSubMeshCount();++i){
      auto sub=mesh->GetSubMesh(i);
      check(sub&&sub->GetIndexCount()%3==0,"not triangulated");
      for(unsigned j=0;j<sub->GetIndexCount();++j){
         auto point=a.Rot().RotateVector(sub->Vertex(sub->GetIndex(j))*scale)+a.Pos();
         check(point.IsFinite(),"nonfinite mesh vertex");
         for(int d=0;d<3;d++)triangles.push_back(point[d]);
      }
   }
   check(!triangles.empty(),"empty Gazebo collision mesh");
   std::ofstream out(snapshot,std::ios::out|std::ios::binary);
   out.write((const char*)triangles.data(),static_cast<std::streamsize>(8*triangles.size()));out.close();
   check(out.good(),"mesh snapshot write failed");
   laser=scout_gpu_open(triangles.data(),int(triangles.size()/9),57600);
   if(!laser)throw std::runtime_error(std::string("GPU init ")+scout_gpu_error());
   std::printf("SCOUT_MESH %s %zu %.12g %.12g %.12g %.12g %.12g %.12g\n",path.c_str(),triangles.size()/9,
      a.Pos().X(),a.Pos().Y(),a.Pos().Z(),scale.X(),scale.Y(),scale.Z());
 }
 void Init() override {
   try{
     check(world&&world->IsPaused()&&ns(world->SimTime())==0,"requires paused world at zero");
     check(std::abs(world->Physics()->GetMaxStepSize()-.001)<1.e-12,"expected 1 ms simulator");
     robot=world->ModelByName("scout_lab");
     check(robot&&robot->IsStatic()&&robot->GetLinks().size()==1,"fixed Scout model missing");
     auto parts=robot->GetLinks().at(0)->GetCollisions().size();
     check(parts>0,"Scout without collision parts");
     geometry();
     std::ifstream file(beams,std::ios::binary);Ray r;
     while(file.read((char*)&r,sizeof(Ray))){
         check(r.offset<turn&&r.id<57600&&(rays.empty()||(rays.back().offset<r.offset&&rays.back().id<r.id)),"invalid laser table");
         rays.push_back(r);
     }
     check(file.eof()&&!file.gcount()&&rays.size()==48845,"invalid laser profile");
     size_t n=rays.size();origins.resize(n*3);raw.resize(n*3);unit.resize(n*3);dist.resize(n);ids.resize(n);
     updater=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo& info){update(info);});
     bridge=Bridge::create([this](Order order){return step(order);});
     std::printf("SCOUT_READY %s %zu %zu\n",scene.c_str(),n,parts);std::fflush(stdout);
   }catch(const std::exception& ex){
     std::fprintf(stderr,"SCOUT_SETUP_ERROR %s\n",ex.what());std::fflush(stderr);
   }
 }
 void update(const common::UpdateInfo& info){
    std::lock_guard<std::mutex> lock(gate);
    if(!moving||!error.empty())return;
    try{
      auto delta=ns(info.simTime)-active.now;
      check(delta==I(samples+1)*1000000&&delta<=turn,"simulator skipped or repeated a tick");
      auto p=active.at(delta);
      robot->SetWorldPose(T(p.x,p.y,p.z,0.,0.,p.yaw),true,delta==turn);
      worst=std::max(worst,diff(robot->WorldPose(),p));
      ++samples;
    }catch(const std::exception& ex){error=ex.what();}
 }
 Report step(Order o){
    check(world->IsPaused()&&ns(world->SimTime())==o.now,"stale stamp or world running");
    o.start=pose(robot->WorldPose());
    {
      std::lock_guard<std::mutex> lock(gate);
      check(!moving,"concurrent motion");
      active=o;samples=0;worst=0.;error.clear();moving=true;
    }
    world->Step(100);
    Report out;out.start=o.start;out.now=ns(world->SimTime());
    {
      std::lock_guard<std::mutex> lock(gate);
      moving=false;
      if(!error.empty())throw std::runtime_error(error);
      out.end=pose(robot->WorldPose());out.intervals=samples;
      out.largest_error=std::max(worst,diff(robot->WorldPose(),o.at(turn)));
    }
    check(out.now==o.now+turn&&out.intervals==100&&out.largest_error<=2.e-7,"unverified motion");
    // The rigid kinematics have been checked at every tick. Interpolate each
    // ray at its own firing offset, including sub-tick command boundaries.
    int n=int(rays.size());
    for(int k=0;k<n;++k){
       const auto& r=rays[k];Pose p=o.at(r.offset);
       double c=std::cos(p.yaw),s=std::sin(p.yaw);
       int j=3*k;
       origins[j]=c*r.o[0]-s*r.o[1]+p.x;origins[j+1]=s*r.o[0]+c*r.o[1]+p.y;origins[j+2]=r.o[2]+p.z;
       double dx=c*r.d[0]-s*r.d[1],dy=s*r.d[0]+c*r.d[1],dz=r.d[2];
       double norm=std::sqrt(dx*dx+dy*dy+dz*dz);
       raw[j]=dx;raw[j+1]=dy;raw[j+2]=dz;
       unit[j]=dx/norm;unit[j+1]=dy/norm;unit[j+2]=dz/norm;
    }
    int fail=scout_gpu_cast(laser,origins.data(),3,unit.data(),n,0.,15.,dist.data(),ids.data());
    if(fail)throw std::runtime_error(std::string("raycast ")+scout_gpu_error());
    out.hits.reserve(n);
    for(int k=0;k<n;++k){
       double t=dist[k];if(!std::isfinite(t)||t<.2)continue;
       int j=3*k;
       out.hits.push_back({float(origins[j]+raw[j]*t),float(origins[j+1]+raw[j+1]*t),float(origins[j+2]+raw[j+2]*t),
            rays[k].id,rays[k].offset,float(origins[j]),float(origins[j+1]),float(origins[j+2]),t});
    }
    return out;
 }
};
GZ_REGISTER_WORLD_PLUGIN(Helios)
}
