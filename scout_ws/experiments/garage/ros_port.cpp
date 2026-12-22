// Adapted from coverage_lab/night/ros_port.cpp. Use only a per-launch local Gazebo channel.
#include <cstdlib>
#include "bridge.hpp"
#include <thread>
#include <array>
#include <cstring>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
namespace scout_lab {
using Packet=trajectory_msgs::msg::JointTrajectory;
using Cloud=sensor_msgs::msg::PointCloud2;
using Field=sensor_msgs::msg::PointField;
using Odom=nav_msgs::msg::Odometry;
using Fault=std_msgs::msg::String;
using Stamp=builtin_interfaces::msg::Time;
Stamp stamp(I t){ Stamp x;x.sec=t/1000000000;x.nanosec=t%1000000000;return x; }
class Port final: public Bridge {
 public:
 rclcpp::Node::SharedPtr node;
 rclcpp::Subscription<Packet>::SharedPtr sub;
 rclcpp::Publisher<Cloud>::SharedPtr points;
 rclcpp::Publisher<Odom>::SharedPtr state;
 rclcpp::Publisher<Fault>::SharedPtr fault;
 rclcpp::executors::SingleThreadedExecutor executor;
 std::thread thread;
 Call run;
 bool failed=false;
 Port(Call call):run(call){
   check(rclcpp::ok(),"Gazebo ROS init required");
   auto env=[](const char* key){auto v=std::getenv(key);return std::string(v?v:"");};
   check(env("ROS_DOMAIN_ID")=="79"&&env("ROS_LOCALHOST_ONLY")=="1"&&env("ROS_DISCOVERY_SERVER").empty(),
         "Garage simulation requires local domain 79");
   const char* ns = std::getenv("SCOUT_GAZEBO_SESSION");
   check(ns && std::string(ns).rfind("/scout_sim/run_",0)==0,"missing simulation session");
   node=std::make_shared<rclcpp::Node>("scout_kinematics",ns,rclcpp::NodeOptions().use_global_arguments(false));
   auto qos=rclcpp::QoS(2).reliable().durability_volatile();
   points=node->create_publisher<Cloud>("registered_scan",qos);
   state=node->create_publisher<Odom>("state_estimation",qos);
   fault=node->create_publisher<Fault>("refusal",rclcpp::QoS(4).reliable());
   sub=node->create_subscription<Packet>("planar_trajectory",qos,[this](Packet::ConstSharedPtr p){on(*p);});
   executor.add_node(node);thread=std::thread([this](){
     try{executor.spin();}catch(const std::exception& e){std::fprintf(stderr,"SCOUT_SPIN_STOP %s\n",e.what());}
   });
 }
 ~Port() override {executor.cancel();if(thread.joinable())thread.join();}
 void on(const Packet& p){
   if(failed)return;
   try{
     check(p.header.frame_id=="scout_sim/base_footprint" && p.joint_names==std::vector<std::string>({"signed_distance_m","yaw_rad"}),"wrong Scout channel");
     Order order;order.now=I(p.header.stamp.sec)*1000000000+p.header.stamp.nanosec;
     double d=0.,a=0.;
     for(const auto& v:p.points){
        check(v.positions.size()==2&&v.velocities.empty()&&v.accelerations.empty()&&v.effort.empty(),"bad command format");
        I t=I(v.time_from_start.sec)*1000000000+v.time_from_start.nanosec;
        order.legs.push_back(Action{t,v.positions[0]-d,v.positions[1]-a});
        d=v.positions[0];a=v.positions[1];
     }
     order.check_input();
     Report r=run(order);
     check(r.now==order.now+turn&&r.intervals==100&&r.largest_error<=2.e-7,"invalid Gazebo step");
     Odom od;od.header.frame_id="map";od.header.stamp=stamp(r.now);od.child_frame_id="scout_sim/base_footprint";
     auto& pose=od.pose.pose;pose.position.x=r.end.x;pose.position.y=r.end.y;pose.position.z=r.end.z;
     const auto& e=r.end;
     const double cr=cos(e.roll/2),sr=sin(e.roll/2),cp=cos(e.pitch/2),sp=sin(e.pitch/2),
                  cy=cos(e.yaw/2),sy=sin(e.yaw/2);
     auto& q=pose.orientation;
     q.w=cy*cp*cr+sy*sp*sr; q.x=cy*cp*sr-sy*sp*cr;
     q.y=cy*sp*cr+sy*cp*sr; q.z=sy*cp*cr-cy*sp*sr;
     // Differentiate the last measured millisecond in the odometry child frame.
     const auto& b=r.previous;
     const double dx=(e.x-b.x)*1000,dy=(e.y-b.y)*1000,dz=(e.z-b.z)*1000;
     const double fwd=cos(e.yaw)*dx+sin(e.yaw)*dy,left=-sin(e.yaw)*dx+cos(e.yaw)*dy;
     const double up=sin(e.pitch)*fwd+cos(e.pitch)*dz;
     auto& v=od.twist.twist.linear;auto& w=od.twist.twist.angular;
     v.x=cos(e.pitch)*fwd-sin(e.pitch)*dz;
     v.y=cos(e.roll)*left+sin(e.roll)*up;v.z=-sin(e.roll)*left+cos(e.roll)*up;
     const double dr=(e.roll-b.roll)*1000,dp=(e.pitch-b.pitch)*1000,dyaw=std::remainder(e.yaw-b.yaw,2*PI)*1000;
     w.x=dr-sin(e.pitch)*dyaw;w.y=cos(e.roll)*dp+sin(e.roll)*cos(e.pitch)*dyaw;
     w.z=-sin(e.roll)*dp+cos(e.roll)*cos(e.pitch)*dyaw;
     Cloud z;z.header.frame_id="map";z.header.stamp=od.header.stamp;z.height=1;z.width=r.hits.size();
     z.is_dense=true;z.is_bigendian=false;z.point_step=sizeof(Hit);z.row_step=z.width*sizeof(Hit);
     const std::array<std::string,9> names={"x","y","z","beam_id","offset_ns","origin_x","origin_y","origin_z","range"};
     for(unsigned j=0;j<names.size();j++){
       Field f;f.name=names[j];f.offset=4*j;f.datatype=j==8?Field::FLOAT64:((j==3||j==4)?Field::UINT32:Field::FLOAT32);f.count=1;z.fields.push_back(f);
     }
     z.data.resize(z.row_step);if(z.row_step)std::memcpy(z.data.data(),r.hits.data(),z.row_step);
     state->publish(od);points->publish(z);
     if(r.now<=3*turn||r.now%1000000000==0){
        std::printf("SCOUT_FRAME %lld %d %u %.12g %.12g %.12g %.4g\n",(long long)r.now,r.intervals,
            z.width,r.end.x,r.end.y,r.end.yaw,r.largest_error);std::fflush(stdout);
     }
   }catch(const std::exception& e){
      failed=true; Fault f;f.data=e.what();std::fprintf(stderr,"SCOUT_FAULT %s\n",e.what());
      if(rclcpp::ok())fault->publish(f);
   }
 }
};
std::shared_ptr<Bridge> Bridge::create(Call call){return std::make_shared<Port>(call);}
}
