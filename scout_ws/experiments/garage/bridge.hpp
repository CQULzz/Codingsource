// Garage adaptation of coverage_lab/night/bridge.hpp. Distances follow the tread plane.
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include <string>
#include <functional>
#include <stdexcept>
#include <memory>

namespace scout_lab {
using I=std::int64_t;
constexpr I turn=100000000;
constexpr double PI=3.14159265358979323846;
inline void check(bool flag,const std::string& why){if(!flag)throw std::runtime_error(why);}
struct Pose {
 double x=0.,y=0.,z=0.,yaw=0.,roll=0.,pitch=0.;
};
struct Action { I until; double d,a; };
struct Order {
 I now=0;
 std::vector<Action> legs;
 Pose start;
 void check_input()const{
   check(now>=0&&now%turn==0&&!legs.empty()&&legs.size()==1,"bad command clock or count");
   I t=0;
   for(const auto& x:legs){
     check(x.until>t && x.until<=turn&&std::isfinite(x.d+x.a),"unordered or nonfinite motion");
     double secs=(x.until-t)*1.e-9;
     check((x.d==0.||x.a==0.)&&std::abs(x.d)<=secs+1.e-8&&std::abs(x.a)<=secs*PI*.5+1.e-8,"Scout limits");
     t=x.until;
   }
   check(t==turn,"command must end on the next scan");
 }
};
struct Hit {
 float x,y,z;
 std::uint32_t beam,offset;
 float ox,oy,oz;
 double range;
};
static_assert(sizeof(Hit)==40,"wire packing");
struct Report {
 I now=0;Pose end,start;std::vector<Hit> hits;
 Pose previous; // Last measured 1 ms interval for body twist.
 int intervals=0;double largest_error=0.;
};
class Bridge {
 public:
 using Call=std::function<Report(Order)>;
 virtual ~Bridge()=default;
 static std::shared_ptr<Bridge> create(Call f);
};
}
