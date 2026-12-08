#pragma once
#include "kernel_bridge.hpp"
#include "mppi_bridge.hpp"
#include "speed_geometry.hpp"
#include "../control_timing.hpp"
#include "mpc_execution_history.hpp"
#include "pass_speed_reference.hpp"

namespace frenet {
struct Control { double speed=0.,angle=0.; };
class LiveMPCC {
  std::unique_ptr<mpcc_bridge::Kernel> mpcc;
  std::unique_ptr<mpcc_bridge::MppiKernel> mppi;
  HeldSteering published;
  double servo=0.,candidate_angle=0.;
  bool coasting=false;
public:
  Json::Value diag;
  LiveMPCC(const std::string& assets,bool use_mppi) {
    if(use_mppi)mppi.reset(new mpcc_bridge::MppiKernel(assets));
    else mpcc.reset(new mpcc_bridge::Kernel(assets));
  }
  void update_execution_time(double now,const HeldSteering& observed) {
    if(observed.valid_at(now) && observed.age(now)<=.50) {
      published=observed;
      servo=observed.estimate(now);
    } else if(published.valid_at(now)) servo=published.estimate(now);
  }
  void confirm_command(double stamp) {published.observe(stamp,candidate_angle);}
  double current_servo_estimate() const {return servo;}
  bool terminal_coasting() const {return coasting;}
  void reset() {
    if(mppi)mppi->reset();else mpcc->reset();
    published=HeldSteering{};coasting=false;servo=candidate_angle=0.;
    diag=Json::Value();
  }
  Control compute(const Path& path,int64_t id,bool following,Pose pose,double speed,double lateral,
                  double yaw_rate,double remaining,double cap,double dt,
                  const std::vector<Point>& obstacles,double reference_cap) {
    std::vector<mpcc_bridge::Pose> reference;
    std::vector<mpcc_bridge::Point> points;
    reference.reserve(path.size());points.reserve(obstacles.size());
    for(const auto& q:path)reference.push_back({q.x,q.y,q.yaw});
    for(const auto& q:obstacles)points.push_back({q.x(),q.y()});
    mpcc_bridge::Output result;
    try {
      result=mppi?mppi->step(reference,{pose.x,pose.y,pose.yaw},speed,lateral,yaw_rate,
                             remaining,std::min(2.,cap),reference_cap,servo):mpcc->step(reference,id,following,{pose.x,pose.y,pose.yaw},speed,lateral,yaw_rate,
                             remaining,std::min(2.,cap),dt,points,reference_cap);
    } catch(const std::exception&) {
      diag=mppi?mppi->diagnostics():mpcc->diagnostics();
      throw;
    }
    diag=std::move(result.diagnostics);
    diag["held_execution_servo_rad"]=servo;
    coasting=result.terminal_coast;candidate_angle=result.angle;
    return {result.speed,result.angle};
  }
};
}
