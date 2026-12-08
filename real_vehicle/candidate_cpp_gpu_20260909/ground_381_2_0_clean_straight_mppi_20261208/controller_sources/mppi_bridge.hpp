#pragma once
#include "kernel_bridge.hpp"

namespace mpcc_bridge {
class MppiKernel {
  struct Impl;
  std::unique_ptr<Impl> impl;
public:
  explicit MppiKernel(const std::string& assets);
  ~MppiKernel();
  void reset();
  const Json::Value& diagnostics() const;
  Output step(const std::vector<Pose>& path, Pose pose, double speed,
              double lateral, double rate, double remaining, double cap,
              double reference_cap, double servo_estimate);
};
}
