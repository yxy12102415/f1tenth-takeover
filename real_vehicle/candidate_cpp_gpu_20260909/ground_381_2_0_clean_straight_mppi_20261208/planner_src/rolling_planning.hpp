#pragma once
#include "core.hpp"
namespace frenet {
// Source-time candidate validation is local, but the returned geometric tail
// retains the real route endpoint. The controller never treats a rolling
// horizon boundary as an artificial braking/arrival target.
struct RollingPlanning {
 bool enabled=false,allow_offset_endpoint=false;
 double min_horizon=2.5,deceleration=.6,response=.5,reserve=.15,acceleration=1.;
 double search_budget=.30,endpoint_along=.30,endpoint_lateral_reserve=.10;
 double preferred_departure=0.,preferred_return=3.6;
 bool adapt_return_to_route_end=false;
 void configure(const Json::Value& j) {
  enabled=j.get("enabled",false).asBool();allow_offset_endpoint=j.get("allow_offset_endpoint",false).asBool();
  min_horizon=j.get("minimum_horizon_m",2.5).asDouble();search_budget=j.get("search_budget_s",.30).asDouble();
  preferred_departure=j.get("preferred_departure_m",0.).asDouble();
  preferred_return=j.get("preferred_return_m",3.6).asDouble();
  adapt_return_to_route_end=j.get("adapt_return_to_route_end",false).asBool();
  if(!std::isfinite(preferred_departure+preferred_return) ||
     (preferred_departure!=0. && (preferred_departure<1.4 || preferred_departure>2.1)) ||
     preferred_return<1.8 || preferred_return>3.6)
   throw std::runtime_error("rolling_transition_limits");
  if(!std::isfinite(min_horizon+search_budget) || min_horizon<2.5 || min_horizon>4. || search_budget<.20 || search_budget>.35)
   throw std::runtime_error("rolling_planning_limits");
 }
 double stop_distance(double speed)const {
  if(!std::isfinite(speed)||std::abs(speed)>2.2)throw std::runtime_error("rolling_speed_invalid");
  double v=std::abs(speed);return v*v/(2*deceleration)+.30*v+.15;
 }
 double horizon(double speed,double command_cap)const {
  if(!std::isfinite(speed+command_cap)||std::abs(speed)>2.2||command_cap<.5||command_cap>2.01)throw std::runtime_error("rolling_speed_invalid");
  // Account for acceleration before the next plan and command/transport
  // response; cap never makes the estimate smaller than measured speed.
  double v=std::max(std::abs(speed),std::min(command_cap,std::abs(speed)+acceleration*response));
  return std::max(min_horizon,stop_distance(v)+response*v+reserve);
 }
 bool coverage(double checked_through,double progress,double remaining,double speed,bool endpoint_fully_checked)const {
  if(!std::isfinite(checked_through+progress+remaining+speed)||checked_through<0||progress<0||remaining<0)return false;
  double available=checked_through-progress;
  // The terminal coast retains live full-body prediction/map admission.
  // A completely validated short terminal tail need not extend past the goal.
  double required=endpoint_fully_checked?std::min(stop_distance(speed),remaining):stop_distance(speed);
  return available+.025>=required;
 }
 bool endpoint(const Assets& a,Pose p,double max_offset)const {
  if(!enabled||!allow_offset_endpoint)return endpoint_match(a,p);
  if(!std::isfinite(p.x+p.y+p.yaw+max_offset))return false;
  Pose end=a.route.back();Point t(std::cos(end.yaw),std::sin(end.yaw)),n(-t.y(),t.x()),delta=p.xy()-end.xy();
  return std::abs(delta.dot(t))<=endpoint_along && std::abs(delta.dot(n))<=std::min(.8,max_offset+endpoint_lateral_reserve);
 }
};
} // namespace frenet
