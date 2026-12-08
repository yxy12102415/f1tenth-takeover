#include "mppi_bridge.hpp"
#include "control_timing.hpp"
#define COMPARISON_SOLVER_DEADLINE_MS (1000. * mppi_frenet::MpcTimingBudget::hard_seconds())
#include "takeover_sim/mppi_control.hpp"
#undef COMPARISON_SOLVER_DEADLINE_MS

namespace mpcc_bridge {
namespace {
constexpr double step_seconds = .05;
constexpr double drive_floor = .50;
constexpr double maximum_speed = 2.;
constexpr double preferred_forward_speed = 1.10;
constexpr double lateral_acceleration_target_mps2 = .90;
}

struct MppiKernel::Impl {
  mppi_frenet::Assets map;
  takeover::MppiControl controller{maximum_speed, 381};
  takeover::MppiControl::World world;
  mppi_frenet::MpcTimingBudget timing;
  bool reached_floor = false;
  bool coasting = false;
  Json::Value diag;

  explicit Impl(const std::string& file): map(file) {
    world.map_margin = .03;
    world.shortfall_weight = 30.;
    world.progress_weight = 4.;
    controller.samples = 96;
  }
};

MppiKernel::MppiKernel(const std::string& file): impl(new Impl(file)) {}
MppiKernel::~MppiKernel() = default;
void MppiKernel::reset() {
  impl->controller.reset();
  impl->timing.reset();
  impl->reached_floor = impl->coasting = false;
  impl->diag = Json::Value();
}
const Json::Value& MppiKernel::diagnostics() const { return impl->diag; }

Output MppiKernel::step(const std::vector<Pose>& path, Pose pose, double speed,
                        double lateral, double rate, double remaining,
                        double cap, double reference_cap, double servo_estimate) {
  using namespace mppi_frenet;
  const double began = mono();
  if(!std::isfinite(speed + remaining + cap + reference_cap + servo_estimate) ||
     cap < drive_floor || cap > maximum_speed || reference_cap < drive_floor)
    throw std::runtime_error("mppi_speed_envelope_invalid");
  const mppi_frenet::Pose current{pose[0], pose[1], pose[2]};
  Path reference;
  reference.reserve(path.size());
  for(const auto& p:path) reference.push_back({p[0], p[1], p[2]});
  const Geometry geometry(reference, current);
  const double distance = std::min(remaining, geometry.arc.back() - geometry.nearest_s);
  const double command = impl->controller.command_speed();
  const double stopping_speed = std::max(command, speed);
  const double cut_distance = stopping_speed * stopping_speed / 1.2 + .05 * stopping_speed;
  impl->coasting |= distance <= .05 ||
      (impl->reached_floor && command <= drive_floor + .10 && distance <= cut_distance);
  impl->diag = Json::Value();
  impl->diag["terminal_coasting"] = impl->coasting;
  impl->diag["control_remaining_m"] = distance;
  if(impl->coasting) {
    impl->diag["predicted_path"] = path_json(Path{current});
    return {0., 0., true, impl->diag};
  }

  // Time-parameterize the same Frenet path used by MPCC. The independent
  // ROS guard still validates the selected rollout against map and live scan.
  TimedReference timed;
  double station = geometry.nearest_s;
  double curve_limit = maximum_speed;
  for(size_t i=0; i<geometry.arc.size(); ++i) {
    if(geometry.arc[i] >= station-.05 && geometry.arc[i] <= station+1.2)
      curve_limit = std::min(curve_limit, std::sqrt(
          lateral_acceleration_target_mps2/std::max(.01,std::abs(geometry.curvature[i]))));
  }
  const double route_speed_limit=std::min({cap,reference_cap,curve_limit});
  const auto speed_limit=[&](double residual) {
    const double stopping_target = std::max(drive_floor,
        std::sqrt(std::pow(.55*.30, 2) + 1.10*std::max(0.,residual-.25)) - .55*.30);
    return std::min(route_speed_limit,stopping_target);
  };
  // Use the previous accepted command to pace the reference when a low-speed
  // wheel reading drops out. The rollout still starts from the measured state.
  const double reference_seed=std::max({0.,speed,std::min(command,speed_limit(distance))});
  double velocity=reference_seed;
  for(int i=0; i<=takeover::MppiControl::horizon; ++i) {
    timed.points.push_back({i*step_seconds, geometry.at(station), velocity});
    const double residual = std::max(0., distance-(station-geometry.nearest_s));
    const double target = speed_limit(residual);
    const double progress_scale=clip((residual-.40)/.70,0.,1.);
    impl->world.preferred_forward_speed[i]=progress_scale*std::min(preferred_forward_speed,target);
    const double next_velocity = clip(target, std::max(0.,velocity-.80*step_seconds),
                                      velocity+step_seconds);
    station += .5*(velocity+next_velocity)*step_seconds;
    velocity = next_velocity;
  }
  const auto result = impl->controller.compute(impl->map, timed, current, speed,
                                                lateral, rate, servo_estimate, impl->world);
  impl->diag = impl->controller.diag;
  impl->diag["predicted_path"] = path_json(impl->controller.accepted_prediction());
  impl->diag["control_remaining_m"] = distance;
  impl->diag["terminal_coasting"] = false;
  impl->diag["minimum_drivable_speed_mps"] = drive_floor;
  impl->diag["reference_seed_mps"] = reference_seed;
  impl->diag["progress_speed_target_mps"] = impl->world.preferred_forward_speed.front();
  impl->diag["progress_speed_shortfall_weight"] = impl->world.shortfall_weight;
  impl->diag["forward_progress_weight"] = impl->world.progress_weight;
  impl->diag["rollout_initial_servo_rad"] = servo_estimate;
  impl->diag["lateral_acceleration_target_mps2"] = lateral_acceleration_target_mps2;
  impl->diag["speed_phase"] = impl->reached_floor ? "driving" : "soft_start";
  const double elapsed = mono() - began;
  impl->diag["controller_compute_ms"] = elapsed*1000.;
  impl->diag["compute_soft_budget_ms"] = 1000*MpcTimingBudget::soft_seconds();
  impl->diag["compute_hard_deadline_ms"] = 1000*MpcTimingBudget::hard_seconds();
  if(const char* stop = impl->timing.observe(elapsed)) throw std::runtime_error(stop);
  if(result.speed > cap+1e-6) throw std::runtime_error("mppi_command_above_envelope");
  impl->reached_floor |= result.speed >= drive_floor;
  return {result.speed, result.angle, false, impl->diag};
}
}
