#pragma once
#include "core.hpp"
namespace frenet {
// Only a previously acquired lead calls this gate. It cannot assign identity,
// renew association/source leases, shrink measured support or discard a track.
struct StraightMotionGate {
 bool allowed=false,departed=false;
 double filtered_lateral=0.,raw_lateral=0.,last_stamp=-INF,exit_since=-INF;
 bool update(Point raw,Point tangent,double source) {
  if(!std::isfinite(source+raw.sum()) || source<=last_stamp) {allowed=false;departed=true;return false;}
  const double dt=std::isfinite(last_stamp)?source-last_stamp:0.;
  bool first=!std::isfinite(last_stamp) || dt>.5;last_stamp=source;
  raw_lateral=raw.dot(Point(-tangent.y(),tangent.x()));
  if(!std::isfinite(raw.norm()) || raw.norm()>1. || raw.dot(tangent)<-.08 || std::abs(raw_lateral)>=.25) {
   allowed=false;departed=true;filtered_lateral=raw_lateral;exit_since=-INF;return false;
  }
  if(first){filtered_lateral=raw_lateral;allowed=false;exit_since=-INF;}
  else filtered_lateral+=(1-std::exp(-dt/.15))*(raw_lateral-filtered_lateral);
  // Moderate lateral evidence must persist, so one support-centre jump does
  // not switch the whole motion model. Large/reversing motion exits at once.
  if(std::abs(raw_lateral)>.18) {
   if(!std::isfinite(exit_since))exit_since=source;
   if(source-exit_since>=.15){allowed=false;departed=true;return false;}
  }else exit_since=-INF;
  if(std::abs(filtered_lateral)<=.12 && std::abs(raw_lateral)<=.18){allowed=true;departed=false;}
  return allowed;
 }
 Json::Value diagnostic()const {
  Json::Value d;d["allowed"]=allowed;d["departure_confirmed"]=departed;d["raw_lateral_mps"]=raw_lateral;d["filtered_lateral_mps"]=filtered_lateral;
  d["enter_lateral_mps"]=.12;d["exit_lateral_mps"]=.18;d["exit_confirmation_s"]=.15;d["immediate_exit_lateral_mps"]=.25;return d;
 }
};
}
