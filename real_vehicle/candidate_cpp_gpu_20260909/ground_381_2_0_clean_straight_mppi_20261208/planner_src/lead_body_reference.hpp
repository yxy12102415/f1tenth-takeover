#pragma once
#include "core.hpp"
namespace frenet {
// Controlled straight-heading trial: a visible face is a measurement of an
// outer rectangle, not its centre. Transform it to a persistent body reference.
// No points are removed and ambiguous axes use prediction, never a fabricated
// velocity measurement. Inspired by shape/motion separation in DATMO.
struct LeadBodyReference {
  bool valid=false,along_observed=false;
  Point centre=Point::Zero();
};
inline LeadBodyReference lead_body_reference(const std::vector<Point>& points,
    Point sensor,double heading,double length,double width,
    bool has_prediction=false,Point prediction=Point::Zero()) {
  LeadBodyReference out;
  if(points.size()<6 || !std::isfinite(sensor.x()+sensor.y()+heading+length+width) ||
     length<.1 || width<.1 || length>.8 || width>.6)return out;
  Point t(std::cos(heading),std::sin(heading)),n(-t.y(),t.x());
  double centre[2];const Point axes[2]={t,n};const double sizes[2]={length,width};
  for(int axis=0;axis<2;++axis) {
    double lo=INF,hi=-INF;
    for(auto p:points) {if(!std::isfinite(p.x()+p.y()))return out;double v=p.dot(axes[axis]);lo=std::min(lo,v);hi=std::max(hi,v);}
    if(hi-lo>sizes[axis]+.08)return out;
    bool observed=true;double sight=sensor.dot(axes[axis]);
    if(hi-lo>=sizes[axis]-.025)centre[axis]=.5*(lo+hi);
    // A thin face normal to this axis fixes its near-edge coordinate.
    // A moderately wide but truncated extent does NOT: it may be half of
    // the perpendicular face cut by the LiDAR FOV. Completing that extent
    // would invent a lateral or longitudinal centre jump.
    else if(hi-lo<=.04 && sight<lo-.02)centre[axis]=lo+.5*sizes[axis];
    else if(hi-lo<=.04 && sight>hi+.02)centre[axis]=hi-.5*sizes[axis];
    else if(has_prediction) {centre[axis]=prediction.dot(axes[axis]);observed=false;}
    else return out;
    if(lo<centre[axis]-.5*sizes[axis]-.04 || hi>centre[axis]+.5*sizes[axis]+.04)return out;
    if(axis==0)out.along_observed=observed;
  }
  out.centre=centre[0]*t+centre[1]*n;out.valid=true;return out;
}
} // namespace frenet
