#pragma once
#include "core.hpp"

namespace frenet {

// Bounds for the commanded straight-running opponent in this closed-course
// trial. The observation age is never reset by subsequent empty scans.
constexpr double kRearLeadObservationLimit = 2.5;
constexpr double kRearLeadSpeedLimit = 1.0;
constexpr double kRearLeadAccelerationLimit = .60;
constexpr double kRearLeadSpeedError = .12;
constexpr double kRearLeadTransverseDrift = .025;
constexpr double kRearLeadPositionError = .02;

struct RearLeadForecast {
  double speed = 0;
  double rear = 0, front = 0, right = 0, left = 0;
  bool speed_is_observed = false;

  static double forward_travel(double time, double speed, double acceleration, double limit) {
    const double ramp = std::min(time, (limit - speed) / acceleration);
    return ramp * (speed + .5 * acceleration * ramp) + (time - ramp) * limit;
  }

  void bounds(Point tangent, double elapsed, Point& lo, Point& hi) const {
    const double low_speed = speed_is_observed ? std::max(0., speed - kRearLeadSpeedError) : 0.;
    const double high_speed = speed_is_observed ? std::min(kRearLeadSpeedLimit, speed + kRearLeadSpeedError) : kRearLeadSpeedLimit;
    const double rear_at_time = rear - kRearLeadPositionError +
        forward_travel(elapsed, low_speed, -kRearLeadAccelerationLimit, 0.);
    const double front_at_time = front + kRearLeadPositionError +
        forward_travel(elapsed, high_speed, kRearLeadAccelerationLimit, kRearLeadSpeedLimit);
    const double lateral_error = kRearLeadPositionError + kRearLeadTransverseDrift * elapsed;
    const Point normal(-tangent.y(), tangent.x());
    lo = Point::Constant(INF);
    hi = Point::Constant(-INF);
    for (double s : {rear_at_time, front_at_time}) {
      for (double d : {right - lateral_error, left + lateral_error}) {
        const Point corner = s * tangent + d * normal;
        lo = lo.cwiseMin(corner);
        hi = hi.cwiseMax(corner);
      }
    }
  }
};

}  // namespace frenet
