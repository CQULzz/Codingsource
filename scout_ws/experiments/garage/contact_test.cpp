// CPU-only contact regression. Input is the original DAE triangle stream on stdin.
#include "contact.hpp"
#include <iostream>
#include <iomanip>
using namespace scout_lab;
int main(){
  try{
    std::vector<double> tris(84313*9);
    std::cin.read(reinterpret_cast<char*>(tris.data()),tris.size()*sizeof(double));
    check(std::cin.good() && std::cin.peek()==EOF,"incomplete mesh");
    Contact fit(tris,{});
    const Pose flat=fit.settle({40,34.,3.4,PI/2});
    Pose p=flat;
    for(int k=0;k<5000;++k)p=fit.advance(p,.001,0);
    auto descent=p;
    check(std::abs(flat.pitch)<.001 && p.z<flat.z-.2 && p.pitch>.07 && std::abs(p.roll)<1e-4,"failed grade entry");
    for(int k=0;k<1000;++k)p=fit.advance(p,0,-PI/2000.);
    check(p.roll<-.07 && std::abs(p.pitch)<1.e-4,"failed banked yaw");
    auto cross=p;
    for(int k=0;k<1000;++k)p=fit.advance(p,0,PI/2000.);
    for(int k=0;k<5000;++k)p=fit.advance(p,-.001,0);
    check((pos(p)-pos(flat)).norm()<.001,"failed return");
    const Pose upper=fit.settle({40,39,6.65,PI/2});
    const Pose lower=fit.settle({40,39,3.17,PI/2});
    check(std::abs(upper.z-lower.z-3.5)<1e-4,"deck confusion");
    int refusals=0;
    for(const Pose& bad: {Pose{40,39,4.5,PI/2},Pose{45,39,3.17,PI/2}}){
      try{fit.settle(bad);}catch(const std::runtime_error&){++refusals;}
    }
    check(refusals==2,"unsupported spawn accepted");
    try{Contact limited(tris,{.05,.05,.02});limited.settle(lower);}
    catch(const std::runtime_error&){++refusals;}
    check(refusals==3,"inclination limit bypassed");
    std::cout << std::setprecision(12) << "{\"ok\":true,\"scope\":\"CPU wheel contacts only, no Gazebo, lidar or HT\","
      << "\"ticks\":12000,\"flat_z_m\":"<<flat.z<<",\"descent_z_m\":"<<descent.z
      <<",\"pitch_rad\":"<<descent.pitch<<",\"cross_roll_rad\":"<<cross.roll
      <<",\"return_error_m\":"<<(pos(p)-pos(flat)).norm()<<",\"deck_separation_m\":"<<upper.z-lower.z
      <<",\"refused\":"<<refusals<<"}\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
