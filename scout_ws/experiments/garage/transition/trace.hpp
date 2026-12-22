// Observer-only trace for the private Garage transition build. CPU records use a disjoint type range.
#pragma once
#include "bridge.hpp"
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>
#include <type_traits>
namespace scout_lab {
struct TraceRecord {
  I kind,ns;
  double x,y,z,roll,pitch,yaw,d,a;
};
static_assert(sizeof(TraceRecord)==80 && std::is_trivially_copyable_v<TraceRecord>);
static_assert(__BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__);
class Trace {
  int fd=-1;
  const I tag;
 public:
  explicit Trace(I source=0):tag(source){}
  Trace(const Trace&)=delete;
  Trace& operator=(const Trace&)=delete;
  ~Trace(){if(fd>=0)::close(fd);}
  void open_exclusive(){
    const auto path=std::getenv("SCOUT_TRANSITION_TRACE");
    check(fd<0 && path && path[0]=='/',"missing private trace path");
    fd=::open(path,O_WRONLY|O_CREAT|O_EXCL|O_CLOEXEC|O_NOFOLLOW,0600);
    check(fd>=0,"cannot start new private trace");
  }
  void put(I kind,I ns,const Pose& p,double d=0,double a=0){
    const TraceRecord row{tag+kind,ns,p.x,p.y,p.z,p.roll,p.pitch,p.yaw,d,a};
    const auto *cursor=reinterpret_cast<const char*>(&row);
    size_t remaining=sizeof row;
    while(remaining){
      auto n=::write(fd,cursor,remaining);
      if(n<0 && errno==EINTR)continue;
      check(n>0,"substep trace write failed");
      remaining-=size_t(n);cursor+=n;
    }
  }
};
}
