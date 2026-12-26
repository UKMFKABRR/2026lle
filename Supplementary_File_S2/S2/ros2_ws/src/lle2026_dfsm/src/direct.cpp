#include "law.hpp"
#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <vector>
#include <array>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <cstdlib>
#include <string>
#include <atomic>

namespace lle2026_dfsm {
namespace ci=controller_interface;
using Return=ci::CallbackReturn;
using State=rclcpp_lifecycle::State;
const std::array<std::string,4> names={"j_hip_r","j_knee_r","j_hip_l","j_knee_l"};
struct Frame {int64_t ns; std::array<Row,4> joints;};
class Direct final : public ci::ControllerInterface {
  Drive d{};
  bool dual=true;
  std::string out;
  std::array<Four,2> boxes{};
  std::array<Loop,4> loops{};
  int tick=-ramp;
  int64_t last=-1;
  std::vector<Frame> samples;
  std::atomic<bool> ready{false};
  rclcpp::TimerBase::SharedPtr timer;
public:
  Return on_init() override {
    try{
      auto_declare<std::string>("folder","");
      auto_declare<std::string>("mode","dual");
      for(const auto *key:{"hip","knee","drive"})
        auto_declare<std::vector<double>>(key,std::vector<double>{});
    }catch(const std::exception &e){
      RCLCPP_ERROR(get_node()->get_logger(),"%s",e.what());return Return::ERROR;
    }
    return Return::SUCCESS;
  }
  ci::InterfaceConfiguration command_interface_configuration() const override {
    ci::InterfaceConfiguration c{ci::interface_configuration_type::INDIVIDUAL,{}};
    for(auto &n:names) c.names.push_back(n+"/effort");
    return c;
  }
  ci::InterfaceConfiguration state_interface_configuration() const override {
    ci::InterfaceConfiguration c{ci::interface_configuration_type::INDIVIDUAL,{}};
    for(auto &n:names) for(auto *v:{"/position","/velocity","/effort"}) c.names.push_back(n+v);
    return c;
  }
  Return on_configure(const State &) override {
    auto node=get_node();
    out=node->get_parameter("folder").as_string();
    auto mode=node->get_parameter("mode").as_string();
    const char *sim=std::getenv("LLE_DFSM_GAZEBO");
    if(!sim || out!=sim || out.empty() || !node->get_parameter("use_sim_time").as_bool()
       || (mode!="dual" && mode!="fixed") || std::filesystem::exists(out+"/samples.csv")){
      RCLCPP_ERROR(node->get_logger(),"Run the dedicated Gazebo launch in a fresh output directory");
      return Return::ERROR;
    }
    dual=mode=="dual";
    for(int i=0;i<2;i++){
      auto a=node->get_parameter(i?"knee":"hip").as_double_array();
      if(a.size()!=4 || !(1.25<=a[0] && a[0]<a[1] && a[1]<=8. &&
                         200.<=a[2] && a[2]<a[3] && a[3]<=900.)) return Return::ERROR;
      std::copy(a.begin(),a.end(),boxes[i].begin());
    }
    auto v=node->get_parameter("drive").as_double_array();
    if(v.size()!=9 || std::any_of(v.begin(),v.end(),[](double x){return !std::isfinite(x)||x<=0.;}))
      return Return::ERROR;
    d={v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]};
    if(d.eta>1. || d.max_v>12. || d.max_tau>150. || d.max_i>12.)return Return::ERROR;
    samples.resize(count+2*ramp);
    timer=node->create_wall_timer(std::chrono::milliseconds(200),[this](){
      if(ready.exchange(false)) save();
    });
    return Return::SUCCESS;
  }
  Return on_activate(const State &) override {
    if(command_interfaces_.size()!=4 || state_interfaces_.size()!=12) return Return::ERROR;
    for(int j=0;j<4;j++){
      if(command_interfaces_[j].get_name()!=names[j]+"/effort" ||
         state_interfaces_[3*j].get_name()!=names[j]+"/position" ||
         state_interfaces_[3*j+1].get_name()!=names[j]+"/velocity" ||
         state_interfaces_[3*j+2].get_name()!=names[j]+"/effort"){
        RCLCPP_ERROR(get_node()->get_logger(),"Interface order mismatch");
        return Return::ERROR;
      }
    }
    tick=-ramp; last=-1; loops={}; ready.store(false);
    return Return::SUCCESS;
  }
  void zero(){for(auto &c:command_interfaces_) c.set_value(0.);}
  Return on_deactivate(const State &) override {zero();return Return::SUCCESS;}
  ci::return_type update(const rclcpp::Time &time,const rclcpp::Duration &) override {
    int64_t ns=time.nanoseconds();
    if(tick>=count+ramp){zero();return ci::return_type::OK;}
    if(last>=0 && ns-last!=1000000){
      zero();RCLCPP_ERROR(get_node()->get_logger(),"Invalid time step %ld ns",long(ns-last));
      return ci::return_type::ERROR;
    }
    last=ns;
    Frame &f=samples[tick+ramp];f.ns=ns;
    for(int j=0;j<4;j++){
      auto q=state_interfaces_[3*j].get_value(),v=state_interfaces_[3*j+1].get_value();
      auto tau=state_interfaces_[3*j+2].get_value();
      f.joints[j]=loops[j].step(j,tick,q,v,tau,boxes[j%2],d,dual);
      const Row &y=f.joints[j];
      if(!std::isfinite(y.raw)||!std::isfinite(y.tau)||std::abs(q)>2.501){
        zero();RCLCPP_ERROR(get_node()->get_logger(),"Invalid Gazebo joint state or control input");
        return ci::return_type::ERROR;
      }
      command_interfaces_[j].set_value(y.tau);
    }
    if(++tick==count+ramp) ready.store(true);
    return ci::return_type::OK;
  }
  // After the scored interval, flush the immutable record from an executor timer.
  void save(){
    std::string path=out+"/samples.csv";
    std::ofstream os(path+".part");
    os<<std::setprecision(16)<<"sim_ns,tick,joint,ref_deg,ref_d,ref_dd,ref_ddd,q_deg,vel_deg_s,acc_deg_s2,error_deg,S,k_V,phi_deg_s2,raw_V,drive_V,current_A,torque_Nm,observed_Nm\n";
    int index=-ramp;
    for(auto &f:samples){
      for(int j=0;j<4;j++){
        const auto &a=f.joints[j];
        os<<f.ns<<','<<index<<','<<names[j];
        for(double x:a.ref) os<<','<<x;
        for(double x:{a.q,a.v,a.a,a.e,a.s,a.k,a.phi,a.raw,a.volt,a.current,a.tau,a.observed})
          os<<','<<x;
        os<<'\n';
      }
      index++;
    }
    os.close();
    if(!os){RCLCPP_ERROR(get_node()->get_logger(),"Failed to save Gazebo output");return;}
    std::filesystem::rename(path+".part",path);
    RCLCPP_INFO(get_node()->get_logger(),"Saved 25,000 simulation frames from the four effort interfaces");
  }
};
}
PLUGINLIB_EXPORT_CLASS(lle2026_dfsm::Direct,controller_interface::ControllerInterface)
