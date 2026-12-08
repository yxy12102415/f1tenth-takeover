#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <jsoncpp/json/json.h>

// The commissioned planner and the MPCC solver have different C++ definitions
// for their maps, paths and trackers. Keep their implementations in separate
// translation units and pass only values across this boundary.
namespace mpcc_bridge {
using Pose = std::array<double,3>;
using Point = std::array<double,2>;
struct Output {
  double speed, angle;
  bool terminal_coast;
  Json::Value diagnostics;
};
class Kernel {
  struct Impl;
  std::unique_ptr<Impl> impl;
public:
  explicit Kernel(const std::string& assets);
  ~Kernel();
  void reset();
  const Json::Value& diagnostics() const;
  Output step(const std::vector<Pose>& path, int64_t plan_id, bool following,
              Pose pose, double speed, double lateral, double rate, double remaining,
              double cap, double dt, const std::vector<Point>& obstacles,
              double reference_cap);
};
}
