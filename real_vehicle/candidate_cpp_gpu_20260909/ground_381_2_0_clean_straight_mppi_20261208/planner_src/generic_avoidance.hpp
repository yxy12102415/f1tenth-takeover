#pragma once
#include "perception.hpp"
#include "corridor.hpp"
#include "speed_geometry.hpp"
#include "tracked_occupancy.hpp"
#include "rolling_planning.hpp"
#include <utility>
#include <map>
namespace frenet {
class GenericAvoidance {
  friend struct GenericProbeAccess;
  const Assets& a;
  DynamicMemory memory;
  Path incumbent;
  double incumbent_offset=0,incumbent_entry=0,incumbent_return=0,incumbent_score=0;
  Json::Value diagnostics,incumbent_terms;
  double observed_lead_front=-INF,observed_lead_stamp=-INF,observed_lead_speed=0.;
  bool pass_clearance_confirmed=false;
  static bool overlap(Pose p,Point lo,Point hi,double extra) {
    double c=std::cos(p.yaw),s=std::sin(p.yaw),hx=.29+extra/2,hy=.155+extra/2;
    Point center=(lo+hi)/2,half=(hi-lo)/2+Point::Constant(extra/2),d=center-p.xy();
    return std::abs(d.x())<=hx*std::abs(c)+hy*std::abs(s)+half.x() &&
      std::abs(d.y())<=hx*std::abs(s)+hy*std::abs(c)+half.y() &&
      std::abs(d.x()*c+d.y()*s)<=hx+half.x()*std::abs(c)+half.y()*std::abs(s) &&
      std::abs(-d.x()*s+d.y()*c)<=hy+half.x()*std::abs(s)+half.y()*std::abs(c);
  }
  static bool quiet_support(const Occupancy& o) {
    const bool mapped_static=o.map_supported && o.hits>=4 && !o.has_moved && o.velocity.norm()<=.03;
    return o.fixed_world || ((!o.hazard || mapped_static) && !o.has_moved && o.velocity.norm()<=.08);
  }
  bool use_measured_lead_hull(const Occupancy& o,const Json::Value& track) const {
    const auto& hull=track["latest_measured_hull"];
    return lead_only_motion_prediction && straight_route && route_aligned_opponent_prior &&
        o.designated_route_lead && o.straight_lead && o.hits>=4 && !o.hazard && !o.map_supported &&
        hull.isArray() && !hull.empty();
  }
  static bool within_measured_clearance(Pose p,const std::vector<Point>& hull,double clearance) {
    const Point tangent(std::cos(p.yaw),std::sin(p.yaw)),normal(-tangent.y(),tangent.x());
    const Point half(.29,.155);
    const std::array<Point,4> corners{{
      Point(-half.x(),-half.y()),Point(-half.x(),half.y()),
      Point(half.x(),half.y()),Point(half.x(),-half.y())}};
    const double limit_squared=clearance*clearance;
    const auto local=[&](const Point& point) {
      const Point delta=point-p.xy();
      return Point(delta.dot(tangent),delta.dot(normal));
    };
    std::vector<Point> local_hull;
    local_hull.reserve(hull.size());
    // Distances from obstacle vertices to the oriented vehicle rectangle.
    for(const Point& point:hull) {
      const Point q=local(point);
      if((q.cwiseAbs()-half).cwiseMax(0.).squaredNorm()<=limit_squared)return true;
      local_hull.push_back(q);
    }
    const auto axis_gap=[&](const Point& unit_axis) {
      double low=INF,high=-INF;
      for(const Point& point:local_hull) {
        const double v=point.dot(unit_axis);
        low=std::min(low,v);high=std::max(high,v);
      }
      const double extent=half.dot(unit_axis.cwiseAbs());
      return std::max(low-extent,-extent-high);
    };
    double separation=std::max(axis_gap(Point(1.,0.)),axis_gap(Point(0.,1.)));
    // Check intersection and reject obviously distant supports before doing
    // the vertex-to-edge checks. Use a single Euclidean clearance on all axes.
    for(size_t i=0;i<local_hull.size();++i) {
      const Point edge=local_hull[(i+1)%local_hull.size()]-local_hull[i];
      const double length=edge.norm();
      if(length>1e-10)
        separation=std::max(separation,axis_gap(Point(-edge.y(),edge.x())/length));
      if(separation>clearance)return false;
    }
    if(separation<=0.)return true;
    // For disjoint convex polygons the closest pair includes a vertex.
    // Obstacle vertices were checked above, so test the four vehicle corners.
    if(local_hull.size()==1)return false;
    for(size_t i=0;i<local_hull.size();++i) {
      const Point& start=local_hull[i];
      const Point edge=local_hull[(i+1)%local_hull.size()]-start;
      const double length_squared=edge.squaredNorm();
      if(length_squared<=1e-20)continue;
      for(const Point& corner:corners) {
        const Point delta=corner-start;
        const double fraction=clip(delta.dot(edge)/length_squared,0.,1.);
        if((delta-fraction*edge).squaredNorm()<=limit_squared)return true;
      }
    }
    return false;
  }
  static bool overlap_occupancy(Pose p,const Occupancy& o,Point lo,Point hi,double extra) {
    if(!overlap(p,lo,hi,extra))return false;
    if(o.samples.empty())return true;
    if(o.measured_static_support)return within_measured_clearance(p,o.samples,extra);
    if(!quiet_support(o) || o.samples.size()<2)return true;
    Point tangent(std::cos(p.yaw),std::sin(p.yaw)),normal(-tangent.y(),tangent.x());
    auto separated=[&](Point axis){
      double length=axis.norm();if(length<1e-10)return false;axis/=length;
      double low=INF,high=-INF;for(auto q:o.samples){double v=q.dot(axis);low=std::min(low,v);high=std::max(high,v);}
      // Same split clearance as box SAT: half on the ego rectangle and
      // half on the obstacle in map axes. Vehicle dimensions stay unchanged.
      double radius=(.29+extra/2)*std::abs(axis.dot(tangent))+(.155+extra/2)*std::abs(axis.dot(normal));
      double padding=extra/2*(std::abs(axis.x())+std::abs(axis.y())),center=p.xy().dot(axis);
      return center+radius<low-padding || center-radius>high+padding;
    };
    if(separated(tangent)||separated(normal)||separated(Point(1,0))||separated(Point(0,1)))return false;
    for(size_t i=0;i<o.samples.size();++i){Point edge=o.samples[(i+1)%o.samples.size()]-o.samples[i];if(separated(Point(-edge.y(),edge.x())))return false;}
    return true;
  }
  Occupancy read(const Json::Value& v) const {
    Occupancy o;o.id=v["id"].asInt();o.stamp=v["stamp"].asDouble();o.hits=v["hits"].asInt();o.has_moved=v.get("has_moved",false).asBool();o.fixed_world=v.get("fixed_world",false).asBool();o.map_supported=v.get("map_supported",false).asBool();o.hazard=v.get("visibility_hazard",false).asBool();
    o.lo=Point(v["xmin"].asDouble(),v["ymin"].asDouble());
    o.hi=Point(v["xmax"].asDouble(),v["ymax"].asDouble());
    o.velocity=Point(v["vx"].asDouble(),v["vy"].asDouble());
    o.sensor=Point(v["sensor_x"].asDouble(),v["sensor_y"].asDouble());
    o.route_prior_observed=v.get("memory_state","observed").asString()=="observed";
    o.designated_route_lead=v.get("semantic_role","")=="lead_vehicle" && v.get("lead_route_aligned",false).asBool();
    o.straight_lead=v.get("semantic_role","")=="lead_vehicle" && v.get("lead_motion_prior","")=="constant_heading_straight";
    o.straight_speed_interval=o.straight_lead && v.get("lead_speed_interval_required",false).asBool();
    o.straight_prior_hold=o.straight_lead && v.get("lead_association_state","")=="bounded_previous_id" && v["lead_prior_hold_s"].isNumeric() && v["lead_prior_hold_s"].asDouble()>=0 && v["lead_prior_hold_s"].asDouble()<=.4;
    o.verified_flank_motion=o.straight_prior_hold && v.get("lead_flank_motion_verified",false).asBool();
    o.held_unresolved_near_lead=v.get("memory_state","")=="predicted_hold" &&
      v.get("semantic_role","")=="unresolved_near_lead";
    o.motion_score=v.get("motion_confirmation_scans",0).asInt();
    const auto& quiet_stamp=v["last_quiet_support_stamp"];
    if(quiet_stamp.isNumeric())o.last_quiet_stamp=quiet_stamp.asDouble();
    if(v.get("semantic_role","")=="occluded_straight_lead") {
      const auto& forecast=v["rear_lead_forecast"];
      for(auto key:{"rear_m","front_m","right_m","left_m","speed_mps"})
        if(!forecast[key].isNumeric() || !std::isfinite(forecast[key].asDouble()))
          throw std::runtime_error("rear_lead_forecast_schema");
      o.rear_lead={forecast["speed_mps"].asDouble(),forecast["rear_m"].asDouble(),
                   forecast["front_m"].asDouble(),forecast["right_m"].asDouble(),
                   forecast["left_m"].asDouble(),forecast.get("speed_is_observed",false).asBool()};
      if(o.rear_lead.rear>o.rear_lead.front || o.rear_lead.right>o.rear_lead.left ||
         o.rear_lead.speed<0. || o.rear_lead.speed>kRearLeadSpeedLimit)
        throw std::runtime_error("rear_lead_forecast_bounds");
      o.has_rear_lead_forecast=true;
    }
    for(auto key:{"stamp","xmin","xmax","ymin","ymax","vx","vy","sensor_x","sensor_y"})
      if(!v[key].isNumeric() || !std::isfinite(v[key].asDouble()))throw std::runtime_error("occupancy_schema");
    if((o.lo.array()>o.hi.array()).any() || o.velocity.norm()>kMaximumObservedObstacleSpeedMps)throw std::runtime_error("occupancy_bounds");
    const bool measured_only=lead_only_motion_prediction && !is_lead_track(v);
    const bool latest=(measured_only && v.isMember("latest_measured_hull")) ||
        use_measured_lead_hull(o,v);
    const auto& hull=v[latest?"latest_measured_hull":"support_hull"];
    if(latest || v.isMember("support_hull")) {
      if(!hull.isArray() || hull.size()>(latest?2048u:128u) || (latest && hull.empty()))
        throw std::runtime_error("occupancy_hull_schema");
      for(const auto& q:hull) {
        if(q.size()!=2 || !q[0].isNumeric() || !q[1].isNumeric())throw std::runtime_error("occupancy_hull_schema");
        Point point(q[0].asDouble(),q[1].asDouble());
        if(!std::isfinite(point.sum()) || (!latest && ((point.array()<o.lo.array()-1e-6).any() ||
           (point.array()>o.hi.array()+1e-6).any())))throw std::runtime_error("occupancy_hull_bounds");
        o.samples.push_back(point);
      }
      o.samples=measured_support_hull(o.samples);
    }
    if(measured_only) {
      if(!latest && v.isMember("retired_measurement")) {
        const auto& original=v["retired_measurement"];
        for(auto key:{"xmin","ymin","xmax","ymax"})
          if(!original[key].isNumeric() || !std::isfinite(original[key].asDouble()))
            throw std::runtime_error("occupancy_retired_measurement_schema");
        o.lo=Point(original["xmin"].asDouble(),original["ymin"].asDouble());
        o.hi=Point(original["xmax"].asDouble(),original["ymax"].asDouble());
        if((o.lo.array()>o.hi.array()).any())throw std::runtime_error("occupancy_bounds");
        o.samples.clear();
      }
      // Older recordings carry only measured extents for compact returns.
      // Use that measurement exactly when the latest hull is unavailable.
      if(o.samples.empty())o.samples=measured_support_hull({o.lo,o.hi,Point(o.lo.x(),o.hi.y()),Point(o.hi.x(),o.lo.y())});
      o.lo=o.hi=o.samples.front();
      for(auto point:o.samples){o.lo=o.lo.cwiseMin(point);o.hi=o.hi.cwiseMax(point);}
      o.measured_static_support=true;
      o.fixed_world=true;
      o.has_moved=false;
      o.velocity.setZero();
    }
    return o;
  }
public:
  mutable Json::Value collision_diagnostic;
  void refresh_prearm_path() {
    // Only the stationary, disabled planner calls this. Observation memory
    // remains intact; discard a warm-up route chosen before PF/shape settled.
    incumbent.clear();incumbent_terms=Json::Value();
    incumbent_offset=incumbent_entry=incumbent_return=incumbent_score=0;
    observed_lead_front=observed_lead_stamp=-INF;
    observed_lead_speed=0.;pass_clearance_confirmed=false;
  }
  int geometric_absorptions=0;
  bool prefer_overtake=false;
  bool finish_after_pass=false;
  bool hold_terminal_passing_clearance=false;
  bool relaxed_race_occupancy=false;
  bool skip_observed_lead_prediction_guard=false;
  bool lead_only_motion_prediction=false;
  static bool is_lead_track(const Json::Value& track) {
    const auto role=track.get("semantic_role","").asString();
    return role=="lead_vehicle" || role=="occluded_straight_lead";
  }
  void set_straight_lead_motion(Json::Value& observation,double cruise,bool running,bool has_run,double hold_limit=.4) const {
    if(!straight_route || !route_aligned_opponent_prior || stationary_scene)return;
    const auto& lead=observation["lead_identity"];
    if(!lead.get("locked",false).asBool() || !lead.get("route_aligned",false).asBool() ||
       !lead["s_m"].isNumeric() || !lead["d_m"].isNumeric() || !lead["age_s"].isNumeric())return;
    const double s=lead["s_m"].asDouble(),d=lead["d_m"].asDouble(),age=lead["age_s"].asDouble();
    const double source=observation["source_scan_stamp"].asDouble()-age;
    const double length=lead["lead_length_m"].asDouble(),width=lead["lead_width_m"].asDouble();
    if(!std::isfinite(s+d+age+source+length+width+cruise+hold_limit) || age<0. || age>hold_limit ||
       hold_limit<.4 || hold_limit>.8 || cruise<=0. || cruise>kMaximumObservedObstacleSpeedMps ||
       length<=0. || width<=0. || length>.6 || width>.6)return;
    const Point origin=lane_point(a.route.front().xy());
    const Point centre=origin+Point(s,d);
    const auto attach_footprint=[&](Json::Value& obj,double speed) {
      auto& body=obj["straight_lead_footprint"];
      body["source_stamp"]=source;body["s_m"]=centre.x();body["d_m"]=centre.y();
      body["length_m"]=length;body["width_m"]=width;body["speed_mps"]=speed;
      if(age>0. && running)body["hold_limit_s"]=hold_limit;
    };
    bool lead_represented=false;
    for(auto& obj:observation["occupancies"]) {
      if(obj.get("semantic_role","")=="occluded_straight_lead")lead_represented=true;
      if(obj.get("semantic_role","")!="lead_vehicle" || !obj.get("lead_route_aligned",false).asBool() ||
         obj.get("lead_motion_prior","")!="constant_heading_straight" ||
         obj.get("visibility_hazard",false).asBool() || obj.get("map_supported",false).asBool())continue;
      // Before throttle, use the observed body at rest. After a STOP command
      // use measured coast velocity when available; STOP alone is not a pose.
      const bool speed_unknown=obj.get("lead_speed_interval_required",false).asBool();
      if(!running && has_run && speed_unknown)continue;
      const double measured=Point(obj["vx"].asDouble(),obj["vy"].asDouble()).dot(lane_tangent);
      const double fit_age=lead.get("motion_fit_age_s",INF).asDouble();
      const bool fresh_fit=!speed_unknown && age<=.20 && std::isfinite(measured) &&
          lead["motion_fit_age_s"].isNumeric() && fit_age>=0. && fit_age<=.30;
      const double speed=clip(measured,0.,kMaximumObservedObstacleSpeedMps);
      if(running) {
        attach_footprint(obj,fresh_fit?speed:cruise);
        obj["straight_lead_footprint"]["speed_source"]=fresh_fit?"recent_lidar_fit":"running_prior";
      } else {
        attach_footprint(obj,has_run?speed:0.);
        obj["straight_lead_footprint"]["speed_source"]=has_run?"measured_coast":"stationary_before_start";
      }
      lead_represented=true;
    }
    auto& occupancies=observation["occupancies"];
    if(lead_represented || !running || age<=0. || occupancies.size()>=128 ||
       !lead["straight_motion_gate"].get("allowed",false).asBool())return;
    // During a short loss, advance the last accepted lead centre. This is a
    // forecast only: current unmatched returns and mapped obstacles survive.
    const Point xy=centre.x()*lane_tangent+centre.y()*lane_normal;
    const Point half=.5*length*lane_tangent.cwiseAbs()+.5*width*lane_normal.cwiseAbs();
    Json::Value obj(Json::objectValue);
    obj["id"]=-1;obj["stamp"]=source;obj["hits"]=4;
    obj["xmin"]=xy.x()-half.x();obj["xmax"]=xy.x()+half.x();
    obj["ymin"]=xy.y()-half.y();obj["ymax"]=xy.y()+half.y();
    obj["vx"]=0.;obj["vy"]=0.;obj["sensor_x"]=xy.x();obj["sensor_y"]=xy.y();
    obj["semantic_role"]="lead_vehicle";obj["lead_route_aligned"]=true;
    obj["memory_state"]="predicted_hold";obj["lead_motion_prior"]="constant_heading_straight";
    obj["straight_lead_footprint_only"]=true;
    attach_footprint(obj,cruise);
    occupancies.append(std::move(obj));
  }
  RollingPlanning rolling;
  bool gentle_departure=false;
  bool incumbent_moving_scene=false;
  bool map_speed_feasibility=false;
  bool stationary_scene=false; // Explicit stationary-obstacle commissioning scope only.
  bool route_aligned_opponent_prior=false;
  double speed_response_headroom=.20;
  double running_floor=.5;
  double preferred_gap=.14; // Preferred swept-body gap before the independent controller check.
  double seed_reserve=.04; // tracking / newly revealed surface allowance
  bool allow_envelope_seeds=true; // probe may isolate the QP for geometry tests
  double max_offset=.75;
  double cap=1.40; // First commissioning: effective cap = 1.25 m/s, acceleration unchanged.
  explicit GenericAvoidance(const Assets& assets):a(assets),memory(assets),
      lane_tangent(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw)),
      lane_normal(-lane_tangent.y(),lane_tangent.x()),
      straight_route(std::all_of(a.route.begin(),a.route.end(),[this](Pose p) {
        return std::abs(wrap(p.yaw-a.route.front().yaw))<.01 &&
               std::abs((p.xy()-a.route.front().xy()).dot(lane_normal))<.02;
      })) {}
  void map_check(Pose p) const {
    if(body_map_reserve(a,p)<0)throw std::runtime_error("generic_full_body_map");
  }
  void observe(const std::vector<Track>& tracks,double source,const std::vector<float>& ranges,
               double amin,double inc,double rmin,double rmax,Pose pose) {
    memory.observe(tracks,source,ranges,amin,inc,rmin,rmax,pose,stationary_scene,lead_only_motion_prediction);
  }
  Json::Value snapshot() const {return memory.snapshot(lead_only_motion_prediction);}
  Json::Value memory_diagnostic() const {return memory.diagnostic();}
  // Controlled-track policy: quiet measured support has zero process growth.
  // Established route-aligned movers get <=2 cm longitudinal / <=1 cm lateral
  // uncertainty below. Unknown/lateral motion and occlusion retain fallback.
  static void unconstrained_bounds(const Occupancy& o,double now,double future,Point& lo,Point& hi,
                                   double observed_motion_discount=0.,bool narrow_static_completion=false,
                                   int extra_depth_axis=-1) {
    double age=now-o.stamp;
    if(age<-.02 || !std::isfinite(age+future) || future<0)throw std::runtime_error("occupancy_prediction_time");
    age=clip(age,0.,1.); // Lifetime is managed by observed/occluded state, never unbounded CV drift.
    const double motion_confidence=clip((o.velocity.norm()-.03)/.15,0.,1.);
    const double total=age+future;
    const double velocity_uncertainty=o.hits<4?.35:(.03+(.05-.02*observed_motion_discount)*motion_confidence);
    // Fresh source age is ordinary prediction time, not instantly full-speed
    // motion uncertainty. Prolonged missed observations additionally expand
    // at the maximum unobserved-motion rate; this never throws on identity.
    // A tiny map-backed residual is a surface measurement, not an unseen
    // vehicle travelling at an arbitrary velocity. Keep its measured support
    // and padding; observed motion or visibility loss revokes this prior.
    const bool mapped_surface=o.map_supported && !o.hazard && !o.has_moved &&
      o.velocity.norm()<=.03 && (o.hi-o.lo).maxCoeff()<=.06;
    const bool stationary_history=quiet_support(o) || mapped_surface;
    // The explicitly commissioned stationary scene has zero obstacle process
    // motion. Keep observation-age/measurement padding; predicting arbitrary
    // acceleration for fixed objects contradicts that scene assumption.
    // Preserve a learned map-backed stationary class through visibility loss.
    // Otherwise every temporarily occluded wall becomes a hypothetical vehicle
    // accelerating into the corridor. Free-space unknowns and observed movers
    // retain the full unknown-motion envelope.
    // Confirmed static classification has priority over an occlusion marker.
    // Otherwise a non-map static object becomes a growing unknown solely
    // because visibility was lost, despite fixed_world remaining true.
    const double uncertainty=stationary_history ? 0. : o.hazard ? .75*future
      : std::min(.55*total,velocity_uncertainty*total+(.04-.01*observed_motion_discount)*total*total+
                            .55*std::max(0.,age-.35));
    Point movement=stationary_history?Point::Zero().eval():Point(o.velocity*(age+future));
    if(o.hazard){movement.setZero();}
    // Complete hidden body AWAY from the measurement sensor. Symmetric
    // dilation in the sight direction invents body in LiDAR-observed free
    // space in front of the visible surface and falsely blocks approach.
    Point missing=o.map_supported || o.hazard || (quiet_support(o) && o.samples.size()>=2) ? Point::Zero().eval() : (Point::Constant(.36)-(o.hi-o.lo)).cwiseMax(Point::Zero()).eval();
    Point direction=(o.lo+o.hi)/2-o.sensor;
    int depth=std::abs(direction.x())>=std::abs(direction.y())?0:1;
    const double measurement_pad=stationary_history?0.:.02;
    Point low_pad=Point::Constant(measurement_pad)+missing*(narrow_static_completion?.25:.5),high_pad=low_pad;
    low_pad[depth]=measurement_pad+(direction[depth]<0?missing[depth]:0.);
    high_pad[depth]=measurement_pad+(direction[depth]>=0?missing[depth]:0.);
    if(extra_depth_axis>=0 && extra_depth_axis!=depth) {
      low_pad[extra_depth_axis]=measurement_pad+(direction[extra_depth_axis]<0?missing[extra_depth_axis]:0.);
      high_pad[extra_depth_axis]=measurement_pad+(direction[extra_depth_axis]>=0?missing[extra_depth_axis]:0.);
    }
    lo=o.lo+movement-low_pad-Point::Constant(uncertainty);
    hi=o.hi+movement+high_pad+Point::Constant(uncertainty);
    // Intersect the CV uncertainty with the bounded-speed reachable region.
    // Do not add a full-speed uncertainty radius ON TOP of full-speed motion.
    const double reachable=std::max(.75,o.velocity.norm()+.10)*total;
    lo=lo.cwiseMax(o.lo-low_pad-Point::Constant(reachable));
    hi=hi.cwiseMin(o.hi+high_pad+Point::Constant(reachable));
  }
  bool route_prior_projection(const Occupancy& o,double now,double& station,Pose& reference) const {
    if(o.measured_static_support || !route_aligned_opponent_prior || !o.route_prior_observed || o.hazard || o.map_supported || o.hits<4 ||
       now-o.stamp<-.02 || now-o.stamp>.50 ||
       (o.hi-o.lo).maxCoeff()<.12 || (o.hi-o.lo).maxCoeff()>.65)return false;
    // Immutable route and exact measured support: no spatial quantization,
    // source-stamp renewal or extrapolation cache. Freshness gates stay above.
    using Key=std::array<double,9>;
    struct Projection {double station;Pose reference;bool aligned;};
    struct Cache {const Assets* assets=nullptr;std::map<Key,Projection> values;};
    static thread_local Cache cache;
    if(cache.assets!=&a){cache.assets=&a;cache.values.clear();}
    Key key{{o.stamp,o.lo.x(),o.lo.y(),o.hi.x(),o.hi.y(),o.velocity.x(),o.velocity.y(),double(o.id),double(o.designated_route_lead)}};
    auto known=cache.values.find(key);
    if(known!=cache.values.end()){station=known->second.station;reference=known->second.reference;return known->second.aligned;}
    Point centre=.5*(o.lo+o.hi);double best=INF;
    for(size_t j=1;j<a.route.size();++j) {
      Point e=a.route[j].xy()-a.route[j-1].xy();
      double f=clip((centre-a.route[j-1].xy()).dot(e)/e.squaredNorm(),0.,1.);
      Point q=a.route[j-1].xy()+f*e;double d=(centre-q).squaredNorm();
      if(d<best){best=d;station=a.arc[j-1]+f*e.norm();reference={q.x(),q.y(),a.route[j-1].yaw+f*wrap(a.route[j].yaw-a.route[j-1].yaw)};}
    }
    Point t(std::cos(reference.yaw),std::sin(reference.yaw)),n(-t.y(),t.x());
    // This is an explicit course assumption, never an identity requirement.
    // Clearly lateral/reversing motion, wall supports and visibility loss
    // immediately revoke it; their original uncertainty stays intact.
    const double route_band=o.designated_route_lead?.65:.35;
    bool aligned=best<=route_band*route_band && std::abs(o.velocity.dot(n))<=.08 && o.velocity.dot(t)>=-.08;
    if(cache.values.size()>=256)cache.values.clear();
    cache.values.emplace(key,Projection{station,reference,aligned});
    return aligned;
  }
  bool rear_lead_admitted(const Occupancy& o,double now) const {
    const double age=now-o.stamp;
    return route_aligned_opponent_prior && o.has_rear_lead_forecast &&
           age>=0. && age<=kRearLeadObservationLimit;
  }
  static bool observed_static_support(const Occupancy& o) {
    return o.fixed_world && o.route_prior_observed && !o.has_moved && !o.hazard &&
      !o.designated_route_lead && !o.straight_lead && !o.has_rear_lead_forecast &&
      o.hits>=4 && o.velocity.norm()<=.03;
  }
  void bounds(const Occupancy& o,double now,double future,Point& lo,Point& hi,double observation_now=INF) const {
    if(o.measured_static_support) {
      if(now-o.stamp<-.02 || !std::isfinite(now+future) || future<0.)
        throw std::runtime_error("occupancy_prediction_time");
      lo=o.lo;hi=o.hi;return;
    }
    const double current=std::isfinite(observation_now)?observation_now:now;
    const double observation_age=current-o.stamp;
    // Tighter generic forecasts require continuing direct observation and
    // confirmed motion. Restore the full uncertainty as those samples age.
    const bool confirmed_mover=relaxed_race_occupancy && o.route_prior_observed &&
      !o.hazard && !o.fixed_world && !o.map_supported && !o.designated_route_lead &&
      !o.straight_lead && !o.has_rear_lead_forecast && o.has_moved &&
      o.hits>=8 && o.motion_score>=3 && observation_age>=0.;
    const double discount=confirmed_mover?clip((.20-observation_age)/.10,0.,1.):0.;
    // For a fresh stationary object whose visible support spans both axes,
    // reduce transverse completion while keeping the full hidden depth.
    const bool narrow_static=relaxed_race_occupancy && observed_static_support(o) &&
      o.hits>=8 && observation_age>=0. && observation_age<=.25 &&
      (o.hi-o.lo).minCoeff()>=.12;
    // A recent elongated flank return may span two separated components.
    // Complete its short axis away from the last sensor when the sensor
    // was beyond the entire observed edge. Retain all measured support
    // and the full completion width. Unobserved objects with no such
    // viewing geometry keep the ordinary two-sided completion.
    const Point span=o.hi-o.lo;
    const int short_axis=span.x()<=span.y()?0:1;
    const double sensor_beyond_edge=std::max(o.lo[short_axis]-o.sensor[short_axis],
                                            o.sensor[short_axis]-o.hi[short_axis]);
    const bool held_flank=relaxed_race_occupancy && o.held_unresolved_near_lead &&
      o.fixed_world && !o.hazard && !o.map_supported && !o.has_moved && o.hits>=8 &&
      o.velocity.norm()<=.03 && observation_age>=0. && observation_age<=.30 &&
      span.maxCoeff()>=.50 && span.minCoeff()<.36 && sensor_beyond_edge>=.25;
    unconstrained_bounds(o,now,future,lo,hi,discount,narrow_static,held_flank?short_axis:-1);
    Point trial_t(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw)),trial_n(-trial_t.y(),trial_t.x());
    // Only in the controlled straight trial, constrain long forecasts of
    // distant, recently quiet returns until repeated translation confirms a
    // mover. Keep every measured return and the immediate CV envelope.
    const double side_offset=std::abs((.5*(o.lo+o.hi)-a.route.front().xy()).dot(trial_n));
    const double side_extent=.5*(o.hi-o.lo).dot(trial_n.cwiseAbs());
    const double since_quiet=o.stamp-o.last_quiet_stamp;
    if(relaxed_race_occupancy && !o.designated_route_lead && !o.hazard && !o.has_rear_lead_forecast &&
       o.route_prior_observed && o.hits>=8 && observation_age>=0. && observation_age<=.20 &&
       since_quiet>=0. && since_quiet<=.45 && o.motion_score==0 &&
       o.has_moved && o.velocity.norm()<=.30 && side_offset-side_extent>=1.0 &&
       (o.hi-o.lo).maxCoeff()<=.60 && future>.55) {
      unconstrained_bounds(o,now,.55,lo,hi);
      const double pad=std::min(.12,.08*(future-.55));
      lo-=Point::Constant(pad);hi+=Point::Constant(pad);
      return;
    }
    if(rear_lead_admitted(o,current)) {
      o.rear_lead.bounds(trial_t,std::max(0.,now-o.stamp)+future,lo,hi);
      return;
    }
    // Identity admission is limited to 0.4 s from its last association;
    // downstream processing retains the existing 0.5 s source-age ceiling.
    const bool short_hold=o.straight_prior_hold && current-o.stamp>=0 && current-o.stamp<=.50;
    if(o.straight_lead && !o.hazard && (o.route_prior_observed || short_hold) && o.hits>=4 && current-o.stamp>=-.02 && current-o.stamp<=.50 && o.velocity.dot(trial_t)>=-.08 && std::abs(o.velocity.dot(trial_n))<=.10) {
      const double total=clip(now-o.stamp,0.,1.)+future;
      const Point relative=o.sensor-.5*(o.lo+o.hi);
      const double transverse_width=(o.hi-o.lo).dot(trial_n.cwiseAbs());
      // After sweeping past a full-width side support, do not complete
      // another body into the side where the laser had free line of sight.
      // Velocity uncertainty still advances the lead's front along the lane.
      if(hold_terminal_passing_clearance && short_hold && o.verified_flank_motion && o.has_moved &&
         current-o.stamp<=.28 && transverse_width>=.26 &&
         relative.dot(trial_t)>.12 && std::abs(relative.dot(trial_n))>.24) {
        const double advancing=std::max(0.,o.velocity.dot(trial_t));
        const double lower_speed=o.straight_speed_interval?0.:std::max(0.,advancing-kRearLeadSpeedError);
        const double upper_speed=o.straight_speed_interval?kRearLeadSpeedLimit:std::min(kRearLeadSpeedLimit,advancing+kRearLeadSpeedError);
        const Point low_shift=trial_t*(lower_speed*total),high_shift=trial_t*(upper_speed*total);
        const Point pad=.015*trial_t.cwiseAbs()+
            (.012+kRearLeadTransverseDrift*total)*trial_n.cwiseAbs();
        lo=o.lo+low_shift.cwiseMin(high_shift)-pad;
        hi=o.hi+low_shift.cwiseMax(high_shift)+pad;
        return;
      }
      Occupancy support=o;support.fixed_world=true;support.has_moved=false;support.velocity.setZero();
      unconstrained_bounds(support,o.stamp,0.,lo,hi);
      // This branch has admitted an explicitly straight-moving lead. Keep
      // its latest measured position, but do not extrapolate support-centre
      // lateral jitter into the passing lane. The unprojected velocity above
      // still controls admission and falls back on lateral motion.
      Point advance=std::max(0.,o.velocity.dot(trial_t))*trial_t*total;
      Point pad=(.02*trial_t.cwiseAbs()+.01*trial_n.cwiseAbs())*clip(total/.5,0.,1.);
      if(short_hold)pad+=Point::Constant(.10*std::max(0.,current-o.stamp));
      if(o.straight_speed_interval) {
        // No reliable body velocity: cover every forward speed in [0, 1]
        // m/s, rather than silently treating the lead as stationary. Lateral
        // growth stays small only within the explicit straight-trial gate.
        Point extent=kMaximumObservedObstacleSpeedMps*total*trial_t;
        lo+=extent.cwiseMin(Point::Zero())-pad;
        hi+=extent.cwiseMax(Point::Zero())+pad;
      } else {lo+=advance-pad;hi+=advance+pad;}
      return;
    }
    double station=0;Pose ref;
    if(!route_prior_projection(o,current,station,ref))return;
    const double age=clip(now-o.stamp,0.,1.),total=age+future;
    const bool stationary=o.fixed_world || (!o.has_moved && o.velocity.norm()<=.08);
    Point t(std::cos(ref.yaw),std::sin(ref.yaw)),n(-t.y(),t.x());
    double along=stationary?0.:o.velocity.dot(t),across=stationary?0.:o.velocity.dot(n);
    const Point centre0=.5*(o.lo+o.hi);const double offset0=(centre0-ref.xy()).dot(n);
    size_t mid=std::min(a.route.size()-1,size_t(std::lower_bound(a.arc.begin(),a.arc.end(),station)-a.arc.begin()));
    size_t ka=mid>2?mid-2:0,kb=std::min(a.route.size()-1,mid+2);
    double kappa=wrap(a.route[kb].yaw-a.route[ka].yaw)/std::max(1e-6,a.arc[kb]-a.arc[ka]);
    const double metric=1.-kappa*offset0;
    if(metric<.35)return; // Singular offset geometry falls back to world-frame CV.
    const double station_rate=along/metric;
    double target=clip(station+station_rate*total,0.,a.arc.back());
    // Do not continue a constrained prediction past the reference endpoint.
    if(station+station_rate*total<0 || station+station_rate*total>a.arc.back())return;
    size_t h=std::min(a.route.size()-1,size_t(std::upper_bound(a.arc.begin(),a.arc.end(),target)-a.arc.begin()));
    size_t l=h?h-1:0;double f=h==l?0:(target-a.arc[l])/(a.arc[h]-a.arc[l]);
    Pose next{a.route[l].x+f*(a.route[h].x-a.route[l].x),a.route[l].y+f*(a.route[h].y-a.route[l].y),a.route[l].yaw+f*wrap(a.route[h].yaw-a.route[l].yaw)};
    Point nt(std::cos(next.yaw),std::sin(next.yaw)),nn(-nt.y(),nt.x());
    Point centre=.5*(o.lo+o.hi);double offset=(centre-ref.xy()).dot(n)+across*total;
    const double tangent_residual=(centre-ref.xy()).dot(t);
    Point destination=next.xy()+offset*nn+tangent_residual*nt;
    Occupancy support=o;support.fixed_world=true;support.has_moved=false;support.velocity.setZero();
    Point low,high;unconstrained_bounds(support,o.stamp,0,low,high,0.,narrow_static);
    double c=std::cos(next.yaw-ref.yaw),s=std::sin(next.yaw-ref.yaw);
    lo=Point::Constant(INF);hi=Point::Constant(-INF);
    for(Point corner:{low,high,Point(low.x(),high.y()),Point(high.x(),low.y())}) {
      Point d=corner-centre,q=destination+Point(c*d.x()-s*d.y(),s*d.x()+c*d.y());
      lo=lo.cwiseMin(q);hi=hi.cwiseMax(q);
    }
    // Position advance follows the route; uncertainty is bounded rather than
    // accumulating an arbitrary lateral acceleration envelope on a known track.
    double longitudinal=stationary?0.:.02*clip(total/.5,0.,1.);
    const double lateral=stationary?0.:.01*clip(total/.5,0.,1.);
    Point pad=longitudinal*nt.cwiseAbs()+lateral*nn.cwiseAbs();
    lo-=pad;hi+=pad;
  }
  bool mapped_static_surface(const Occupancy& o) const {
    // Strong geometric wall prior, narrower than map_supported's 23 cm
    // association gate. Keep measured support; only unseen motion growth is
    // replaced by fixed-surface padding. Observed motion revokes the prior.
    if(!o.map_supported || o.has_moved || o.hits<4 || o.velocity.norm()>.03 ||
       (o.hi-o.lo).maxCoeff()>.60)return false;
    int near=0;
    for(int x=0;x<3;++x)for(int y=0;y<3;++y) {
      Point q(o.lo.x()+.5*x*(o.hi.x()-o.lo.x()),o.lo.y()+.5*y*(o.hi.y()-o.lo.y()));
      double gap=a.clearance(q);
      if(gap>.150001)return false;
      if(gap<=.100001)++near;
    }
    return near>=8;
  }
  enum class SceneGroup {All,Static,Moving};
  const Point lane_tangent,lane_normal;
  const bool straight_route;
  Point lane_point(Point p) const {return {p.dot(lane_tangent),p.dot(lane_normal)};}
  Pose lane_pose(Pose p) const {
    const Point q=lane_point(p.xy());return {q.x(),q.y(),wrap(p.yaw-a.route.front().yaw)};
  }
  struct PreparedObject {
    Occupancy raw,support;Json::Value original;Point low,high;
    Point lane_low,lane_high,lead_hull_velocity=Point::Zero();
    double lead_footprint_stamp=0.,lead_footprint_speed=0.;
    bool lead_footprint=false,lead_measured_hull=false;
    bool wall_prior=false,is_static=false,invariant=false,lane_box=false;
  };
  struct PreparedScene {
    const Assets* assets=nullptr;double now=0,observation_now=0;bool route_prior=false;
    std::vector<PreparedObject> objects;
    bool time_dependent=false;
    double last_observed_rear_lead_front=-INF;
  };
  double lead_front_for_return(const PreparedScene& scene,double source) {
    double front=scene.last_observed_rear_lead_front;
    for(const auto& row:scene.objects) {
      const auto& o=row.raw;
      if(o.hazard || o.map_supported)continue;
      if(row.lead_footprint) {
        const double position=row.lane_high.x()+row.lead_footprint_speed*
          std::max(0.,source-row.lead_footprint_stamp);
        front=std::max(front,position);
      }
      // A measured stationary lead and a seen flank still define the front of
      // the vehicle. A noisy lateral speed estimate cannot erase that geometry.
      const double age=source-o.stamp;
      if(row.original.get("semantic_role","")!="lead_vehicle" || !o.route_prior_observed ||
         !std::isfinite(age) || age<-.02 || age>.30)continue;
      const double length=.33;
      const auto support=[&](const Point& p,const Point& q) {
        return Point(lane_tangent.x()>=0.?q.x():p.x(),lane_tangent.y()>=0.?q.y():p.y()).dot(lane_tangent);
      };
      // Project the fresh scan hull itself. The world-axis boxes also contain
      // historical support and their corners need not represent any return.
      double low=INF,high=-INF;
      const auto& hull=row.original["latest_measured_hull"];
      if(hull.isArray() && row.original.get("memory_state","").asString()=="observed") {
        for(const auto& p:hull) {
          if(!p.isArray() || p.size()!=2 || !p[0].isNumeric() || !p[1].isNumeric())continue;
          const double station=Point(p[0].asDouble(),p[1].asDouble()).dot(lane_tangent);
          if(std::isfinite(station)){low=std::min(low,station);high=std::max(high,station);}
        }
      }
      if(!std::isfinite(high)){high=support(o.lo,o.hi);low=-support(-o.hi,-o.lo);}
      double measured_front=high;
      const auto& model=row.original["lead_body_model"];
      const auto& center=model["center_xy"];
      if(model.get("valid",false).asBool() && center.isArray() && center.size()==2 &&
         center[0].isNumeric() && center[1].isNumeric() &&
         std::isfinite(center[0].asDouble()+center[1].asDouble())) {
        measured_front=std::max(high,Point(center[0].asDouble(),center[1].asDouble()).dot(lane_tangent)+length/2.);
      } else if(o.sensor.dot(lane_tangent)<low-.03) {
        // Only a rear view justifies adding the hidden length forward. When
        // alongside, a partial flank must not be treated as the rear bumper.
        measured_front=std::max(high,low+length);
      }
      const double stamp=row.lead_footprint?row.lead_footprint_stamp:o.stamp;
      const double speed=row.lead_footprint?row.lead_footprint_speed:
          clip(o.velocity.dot(lane_tangent),0.,kMaximumObservedObstacleSpeedMps);
      if(row.lead_footprint)measured_front=std::max(measured_front,row.lane_high.x());
      if(stamp>observed_lead_stamp) {
        observed_lead_front=measured_front;observed_lead_stamp=stamp;observed_lead_speed=speed;
      } else if(stamp==observed_lead_stamp) observed_lead_front=std::max(observed_lead_front,measured_front);
      front=std::max(front,measured_front+speed*std::max(0.,source-stamp));
    }
    if(!std::isfinite(front) && source>=observed_lead_stamp && source-observed_lead_stamp<=.8)
      front=observed_lead_front+observed_lead_speed*(source-observed_lead_stamp);
    return front;
  }
  bool observed_lane_box(PreparedObject& row,double now) const {
    const auto& o=row.raw;
    const auto& hull=row.original["latest_measured_hull"];
    if(!straight_route || !route_aligned_opponent_prior || !fresh_observed_lead(o,now) ||
       o.hits<4 || o.velocity.dot(lane_tangent)<-.08 || std::abs(o.velocity.dot(lane_normal))>.10 ||
       !hull.isArray() || hull.size()<2 || hull.size()>2048)return false;
    Point low=Point::Constant(INF),high=Point::Constant(-INF);
    for(const auto& p:hull) {
      if(!p.isArray() || p.size()!=2 || !p[0].isNumeric() || !p[1].isNumeric())return false;
      const Point v(p[0].asDouble(),p[1].asDouble());
      if(!v.allFinite())return false;
      const Point q=lane_point(v);low=low.cwiseMin(q);high=high.cwiseMax(q);
    }
    // Measured 381 test car, including wheels. Preserve all current returns
    // and complete the unseen body only when its viewing geometry is usable.
    constexpr double length=.33,width=.27;
    const Point sensor=lane_point(o.sensor);
    const auto& model=row.original["lead_body_model"];
    const auto& centre=model["center_xy"];
    if(model.get("valid",false).asBool() && centre.isArray() && centre.size()==2 &&
       centre[0].isNumeric() && centre[1].isNumeric() && model["heading_rad"].isNumeric() &&
       std::abs(wrap(model["heading_rad"].asDouble()-a.route.front().yaw))<.01 &&
       model["length_m"].isNumeric() && std::abs(model["length_m"].asDouble()-length)<1e-6 &&
       model["width_m"].isNumeric() && std::abs(model["width_m"].asDouble()-width)<1e-6) {
      const Point q=lane_point(Point(centre[0].asDouble(),centre[1].asDouble()));
      const Point half(length/2,width/2);
      if(!q.allFinite() || ((q+half+Point::Constant(.05)).array()<low.array()).any() ||
         ((q-half-Point::Constant(.05)).array()>high.array()).any())return false;
      low=low.cwiseMin(q-half);high=high.cwiseMax(q+half);
    } else {
      const bool see_rear=sensor.x()<low.x()-.20;
      const bool see_front=sensor.x()>high.x()+.20;
      const bool see_right=sensor.y()<low.y()-.12;
      const bool see_left=sensor.y()>high.y()+.12;
      const bool end_support=(see_rear || see_front) && high.y()-low.y()>=.16;
      const bool flank_support=(see_right || see_left) && high.x()-low.x()>=.19;
      if(!end_support && !flank_support)return false;
      // When passing, the observed hull may switch from the rear to a long
      // side or the front. Complete away from the observed face in that case.
      const Point middle=.5*(low+high);
      if(see_rear)high.x()=std::max(high.x(),low.x()+length);
      else if(see_front)low.x()=std::min(low.x(),high.x()-length);
      else {low.x()=std::min(low.x(),middle.x()-length/2);high.x()=std::max(high.x(),middle.x()+length/2);}
      if(flank_support && high.y()-low.y()<.22) {
        if(see_right)high.y()=std::max(high.y(),low.y()+width);
        else low.y()=std::min(low.y(),high.y()-width);
      } else {low.y()=std::min(low.y(),middle.y()-width/2);high.y()=std::max(high.y(),middle.y()+width/2);}
    }
    row.lane_low=low-Point(.02,.02);row.lane_high=high+Point(.02,.02);
    return true;
  }
  bool prepare_lead_footprint(PreparedObject& row,double now) const {
    const auto& body=row.original["straight_lead_footprint"];
    const auto& o=row.raw;
    if(!body.isObject())return false;
    const double max_age=body.get("hold_limit_s",.50).asDouble();
    if(!straight_route || !route_aligned_opponent_prior || stationary_scene ||
       !o.designated_route_lead || !o.straight_lead || o.hazard || o.map_supported || o.hits<4 ||
       !std::isfinite(max_age) || max_age<.4 || max_age>.8 ||
       now-o.stamp<-.02 || now-o.stamp>max_age)return false;
    for(auto key:{"source_stamp","s_m","d_m","length_m","width_m","speed_mps"})
      if(!body[key].isNumeric() || !std::isfinite(body[key].asDouble()))return false;
    const double stamp=body["source_stamp"].asDouble(),speed=body["speed_mps"].asDouble();
    const double length=body["length_m"].asDouble(),width=body["width_m"].asDouble();
    if(now-stamp<-.02 || now-stamp>max_age || speed<0. || speed>kMaximumObservedObstacleSpeedMps ||
       length<=0. || width<=0. || length>.6 || width>.6)return false;
    const Point centre(body["s_m"].asDouble(),body["d_m"].asDouble()),half(length/2,width/2);
    row.lane_low=centre-half;row.lane_high=centre+half;
    row.lead_footprint_stamp=stamp;row.lead_footprint_speed=speed;
    return true;
  }
  PreparedScene prepare_observations(const Json::Value& occupancy,double now,double observation_now=INF) const {
    if(!occupancy.isArray() || occupancy.size()>128)throw std::runtime_error("occupancy_missing");
    PreparedScene scene;scene.assets=&a;scene.now=now;scene.observation_now=std::isfinite(observation_now)?observation_now:now;scene.route_prior=route_aligned_opponent_prior;
    scene.objects.reserve(occupancy.size());
    for(const auto& value:occupancy) {
      PreparedObject row;row.original=value;row.raw=read(value);row.support=row.raw;
      // Identity only emits this record after observing the lead behind the ego.
      // Retain its last measured front for the merge decision, but do not
      // turn an unobserved rear approach into a future collision veto.
      if(row.raw.has_rear_lead_forecast) {
        if(rear_lead_admitted(row.raw,scene.observation_now))
          scene.last_observed_rear_lead_front=std::max(scene.last_observed_rear_lead_front,row.raw.rear_lead.front);
        continue;
      }
      row.lead_footprint=prepare_lead_footprint(row,scene.observation_now);
      if(!row.lead_footprint && value.get("straight_lead_footprint_only",false).asBool())continue;
      if(row.lead_footprint) {
        row.raw.straight_speed_interval=false;
        row.raw.velocity=row.lead_footprint_speed*lane_tangent;
      }
      row.lead_measured_hull=!row.lead_footprint && use_measured_lead_hull(row.raw,value);
      if(row.lead_measured_hull) {
        // Start from the last observed contour and translate it along the
        // known lane. Loss of the speed fit does not enlarge the contour.
        row.low=row.high=row.support.samples.front();
        for(const auto& point:row.support.samples) {
          row.low=row.low.cwiseMin(point);
          row.high=row.high.cwiseMax(point);
        }
        if(!quiet_support(row.raw))
          row.lead_hull_velocity=std::max(0.,row.raw.velocity.dot(lane_tangent))*lane_tangent;
      }
      row.is_static=row.lead_footprint?row.lead_footprint_speed==0.:
        row.lead_measured_hull?row.lead_hull_velocity.isZero(0.):
        !row.raw.straight_speed_interval && (row.raw.hazard || (!row.raw.has_moved && row.raw.velocity.norm()<=.08));
      row.wall_prior=mapped_static_surface(row.support);
      if(row.wall_prior){row.support.hazard=false;row.support.fixed_world=true;}
      row.invariant=(row.lead_footprint || row.lead_measured_hull)?row.is_static:
          quiet_support(row.support) && !row.support.straight_speed_interval;
      scene.time_dependent|=!row.invariant;
      row.lane_box=row.lead_footprint || (!row.lead_measured_hull && observed_lane_box(row,scene.observation_now));
      if(!row.lead_footprint && !row.lead_measured_hull)
        bounds(row.support,now,0.,row.low,row.high,scene.observation_now);
      scene.objects.push_back(std::move(row));
    }
    return scene;
  }
  void check_scene_identity(const PreparedScene& scene) const {
    if(scene.assets!=&a || scene.route_prior!=route_aligned_opponent_prior)
      throw std::runtime_error("prepared_observation_context_changed");
  }
  void forecast_region(const PreparedObject& row,const PreparedScene& scene,double future,Point& lo,Point& hi) const {
    if(!std::isfinite(future) || future<0)throw std::runtime_error("occupancy_prediction_time");
    if(row.lead_footprint) {
      const double elapsed=std::max(0.,scene.now-row.lead_footprint_stamp)+future;
      const Point advance(elapsed*row.lead_footprint_speed,0.);
      lo=row.lane_low+advance;hi=row.lane_high+advance;
    } else if(row.lead_measured_hull) {
      const double elapsed=clip(scene.now-row.raw.stamp,0.,1.)+future;
      const Point advance=row.lead_hull_velocity*elapsed;
      lo=row.low+advance;hi=row.high+advance;
    } else if(row.lane_box) {
      const double elapsed=clip(scene.now-row.raw.stamp,0.,1.)+future;
      const double v=std::max(0.,row.raw.velocity.dot(lane_tangent));
      const double lo_speed=row.raw.straight_speed_interval?0.:v;
      const double hi_speed=row.raw.straight_speed_interval?kMaximumObservedObstacleSpeedMps:v;
      const Point pad=Point(.02,.01)*clip(elapsed/.5,0.,1.);
      lo=row.lane_low+Point(elapsed*lo_speed,0.)-pad;
      hi=row.lane_high+Point(elapsed*hi_speed,0.)+pad;
    } else if(row.invariant || future==0.){lo=row.low;hi=row.high;}
    else bounds(row.support,scene.now,future,lo,hi,scene.observation_now);
  }
  bool overlap_forecast(Pose p,const PreparedObject& row,Point lo,Point hi,double gap) const {
    if(row.lead_measured_hull) {
      if(!overlap(p,lo,hi,gap))return false;
      const Point advance=lo-row.low;
      p.x-=advance.x();p.y-=advance.y();
      return within_measured_clearance(p,row.support.samples,gap);
    }
    return row.lane_box?overlap(lane_pose(p),lo,hi,gap):overlap_occupancy(p,row.support,lo,hi,gap);
  }
  double obstacle_gap(const Occupancy& o,double now,double future,double standard) const {
    if(!relaxed_race_occupancy || standard>.083001)return standard;
    // The same-ID lead exception requires verified passing geometry. The
    // compact static margin applies only to established, observed objects.
    const double age=now-o.stamp;
    const bool held_lead=o.verified_flank_motion && !o.hazard && age>=0. && age<=.28 && future<=.65;
    if(held_lead || observed_static_support(o))
      return std::min(standard,standard<=.080001?.01:.013);
    return standard;
  }
  // A positive association is intentionally narrower than the motion prior:
  // an occluded, stale, ambiguous, or map-backed return never earns 1 cm here.
  static bool fresh_observed_lead(const Occupancy& o,double now) {
    const double age=now-o.stamp;
    return o.designated_route_lead && o.straight_lead && o.route_prior_observed &&
           !o.straight_prior_hold && !o.hazard && !o.map_supported && age>=0. && age<=.30;
  }
  // Caller checks the map once at this exact pose. The immutable preparation
  // never survives this observation/time context or refreshes source stamps.
  void check_prepared_obstacles(Pose p,const PreparedScene& scene,double future,double clearance=.08,
       SceneGroup group=SceneGroup::All,bool skip_checked_static=false,bool restoration=false) const {
    check_scene_identity(scene);
    for(const auto& row:scene.objects) {
      if((group==SceneGroup::Static && !row.is_static) || (group==SceneGroup::Moving && row.is_static) ||
         (skip_checked_static && row.is_static && row.invariant))continue;
      Point lo,hi;forecast_region(row,scene,future,lo,hi);
      const double gap=restoration
          ? (relaxed_race_occupancy && fresh_observed_lead(row.raw,scene.observation_now) ? .01 : .08)
          : obstacle_gap(row.support,scene.observation_now,future,clearance);
      if(overlap_forecast(p,row,lo,hi,gap)) {
        collision_diagnostic=Json::Value(Json::objectValue);
        collision_diagnostic["occupancy"]=row.original;
        collision_diagnostic["mapped_static_surface_prior"]=row.wall_prior;
        collision_diagnostic["shape_model"]=row.lead_measured_hull?"straight_lead_measured_hull":
          row.lead_footprint?"straight_lead_body_footprint":row.lane_box?"straight_lead_lane_box":
          (row.support.measured_static_support || (quiet_support(row.support)&&row.support.samples.size()>=2))?"measured_convex_support":"box";
        collision_diagnostic["now"]=scene.now;collision_diagnostic["future_s"]=future;
        collision_diagnostic["predicted_box"]=Json::Value(Json::arrayValue);
        if(row.lead_measured_hull) {
          const Point advance=lo-row.low;
          for(const auto& point:row.support.samples) {
            Json::Value xy(Json::arrayValue);xy.append(point.x()+advance.x());xy.append(point.y()+advance.y());
            collision_diagnostic["predicted_polygon_xy"].append(xy);
          }
        } else if(row.lane_box) {
          for(Point corner:{lo,Point(hi.x(),lo.y()),hi,Point(lo.x(),hi.y())}) {
            const Point world=corner.x()*lane_tangent+corner.y()*lane_normal;
            auto& vertices=collision_diagnostic["predicted_polygon_xy"];
            Json::Value xy(Json::arrayValue);xy.append(world.x());xy.append(world.y());vertices.append(xy);
          }
        } else for(double z:{lo.x(),lo.y(),hi.x(),hi.y()})collision_diagnostic["predicted_box"].append(z);
        collision_diagnostic["ego_pose"]=path_json(Path{p})[0];
        collision_diagnostic["clearance_m"]=gap;
        throw std::runtime_error("generic_predicted_occupancy_conflict");
      }
    }
  }
  void pose_check(Pose p,const Json::Value& occupancy,double now,double future,double clearance=.08) const {
    map_check(p);auto scene=prepare_observations(occupancy,now);
    check_prepared_obstacles(p,scene,future,clearance);
  }
  double check_emergency_map_coast(Pose pose,double speed,double servo) const {
    auto path=emergency_coast_path(pose,speed,servo);double reserve=INF;
    for(size_t j=0;j<path.size();++j) {
      Pose before=j?path[j-1]:path[j];int steps=std::max(1,int(std::ceil((path[j].xy()-before.xy()).norm()/.02)));
      for(int k=0;k<=steps;++k) {
        double f=double(k)/steps;
        Pose q{before.x+f*(path[j].x-before.x),before.y+f*(path[j].y-before.y),before.yaw+f*wrap(path[j].yaw-before.yaw)};
        reserve=std::min(reserve,body_map_reserve(a,q));
        if(reserve<0)throw std::runtime_error("generic_emergency_coast_map_conflict");
      }
    }
    return reserve;
  }
  std::pair<Pose,double> prediction_corridor(Pose reference,const Json::Value& occupancy,double now,double future) const {
    // Symmetric local tube, checked at both edges with the same forecast and
    // full body as the independent guard. No observed object is discarded.
    return prediction_corridor_prepared(reference,prepare_observations(occupancy,now),future);
  }
  std::pair<Pose,double> prediction_corridor_prepared(Pose reference,const PreparedScene& scene,double future) const {
    check_scene_identity(scene);
    Point normal(-std::sin(reference.yaw),std::cos(reference.yaw));
    // All tube probes at this stage share the exact observation/time. Form
    // its forecast once, rather than projecting/parsing every object for each
    // lateral trial. Map and oriented-body checks still run at every trial.
    struct ForecastRegion {const PreparedObject* object;Point lo,hi;double gap;};
    std::vector<ForecastRegion> boxes;
    for(const auto& row:scene.objects) {
      Point lo,hi;forecast_region(row,scene,future,lo,hi);boxes.push_back({&row,lo,hi,obstacle_gap(row.support,scene.observation_now,future,.083)});
    }
    auto admissible=[&](Pose centre,double radius) {
      try {
        for(int side:{-1,1}) {
          Pose q=centre;q.x+=side*radius*normal.x();q.y+=side*radius*normal.y();
          map_check(q);
          for(const auto& box:boxes)if(overlap_forecast(q,*box.object,box.lo,box.hi,box.gap))return false;
        }
        return true;
      }catch(const std::exception&){return false;}
    };
    if(admissible(reference,.20))return {reference,.20};
    // Use the nearest free tube when the nominal path lies against its
    // predicted boundary. This small stage-local normal correction avoids
    // requiring perfect tracking of a zero-width centreline. Search at most
    // 12 cm from the reference; every trial keeps the same exact body/map
    // clearance. This does not enlarge the accepted collision envelope. The optimizer
    // still enforces dynamics/rates; independent swept-body checks remain.
    Pose centre=reference;bool found=false;
    for(int step=0;step<=24 && !found;++step)for(int side:{-1,1}) {
      Pose q=reference;double offset=side*.005*step;
      q.x+=offset*normal.x();q.y+=offset*normal.y();
      if(admissible(q,.02)){centre=q;found=true;break;}
    }
    if(!found)throw std::runtime_error("joint_prediction_corridor_unavailable");
    double lo=0.,hi=.20;
    for(int k=0;k<7;++k){double mid=.5*(lo+hi);if(admissible(centre,mid))lo=mid;else hi=mid;}
    return {centre,lo};
  }
  double state_coast_speed_cap(Pose pose,double servo,double upper) const {
    if(!std::isfinite(upper+servo) || upper<running_floor || upper>2.)throw std::runtime_error("coast_speed_cap_input");
    auto admissible=[&](double v) {
      try {
        for(int side:{-1,0,1}) {
          Pose q=pose;q.yaw+=side*.03;
          if(!coast_reserve_feasible(q,v,clip(servo+side*.02,-.27,.27),.03))return false;
        }
        return true;
      }catch(const std::exception&){return false;}
    };
    if(!admissible(running_floor))throw std::runtime_error("state_coast_below_drivable_floor");
    if(admissible(upper))return upper;
    double lo=running_floor,hi=upper;
    for(int i=0;i<5;++i){double middle=(lo+hi)/2;if(admissible(middle))lo=middle;else hi=middle;}
    return lo;
  }
  bool coast_reserve_feasible(Pose pose,double speed,double servo,double required) const {
    // Same swept poses and reserve as check_emergency_map_coast. The EDT is
    // 1-Lipschitz on cell centres. Include a full cell diagonal for query
    // quantization and the map boundary (outside-map queries return zero).
    // A positive lower bound certifies every body-grid sample; ambiguous
    // poses use the original exact reserve. No clearance is approximated up.
    const double radius=std::hypot(.29,.155),cover=std::hypot(.58/12,.31/8)/2;
    auto path=emergency_coast_path(pose,speed,servo);
    for(size_t j=0;j<path.size();++j) {
      Pose before=j?path[j-1]:path[j];
      int steps=std::max(1,int(std::ceil((path[j].xy()-before.xy()).norm()/.02)));
      for(int k=0;k<=steps;++k) {
        double f=double(k)/steps;
        Pose q{before.x+f*(path[j].x-before.x),before.y+f*(path[j].y-before.y),before.yaw+f*wrap(path[j].yaw-before.yaw)};
        double boundary=std::min({q.x-a.ox,a.ox+a.width*a.res-q.x,q.y-a.oy,a.oy+a.height*a.res-q.y});
        double lower=std::min(a.clearance(q.xy())-std::sqrt(2.)*a.res,boundary)-radius-a.wall_margin-cover;
        if(lower>=required+.000001)continue;
        if(body_map_reserve(a,q)<required)return false;
      }
    }
    return true;
  }
  void check_prediction_scene(const Path& prediction,const PreparedScene& scene,bool restoration,bool check_map=true) const {
    if(prediction.empty() || prediction.size()>300)throw std::runtime_error("generic_prediction_shape");
    for(size_t i=0;i<prediction.size();++i) {
      Pose prev=i?prediction[i-1]:prediction[i];
      int count=std::max(1,int(std::ceil((prediction[i].xy()-prev.xy()).norm()/.02)));
      if(restoration) {
        const double corner_arc=std::hypot(.29,.155)*std::abs(wrap(prediction[i].yaw-prev.yaw));
        count=std::max(count,int(std::ceil(corner_arc/.02)));
      }
      for(int k=0;k<=count;++k) {
        double f=double(k)/count;
        Pose q{prev.x+f*(prediction[i].x-prev.x),prev.y+f*(prediction[i].y-prev.y),prev.yaw+f*wrap(prediction[i].yaw-prev.yaw)};
        if(check_map)map_check(q);
        check_prepared_obstacles(q,scene,.05*(i?double(i-1)+f:0.),.08,SceneGroup::All,false,restoration);
      }
    }
  }
  void check_prediction(const Path& prediction,const Json::Value& occupancy,double now,bool check_map=true) const {
    collision_diagnostic=Json::Value();
    auto scene=prepare_observations(occupancy,now);
    if(skip_observed_lead_prediction_guard) {
      auto& objects=scene.objects;
      objects.erase(std::remove_if(objects.begin(),objects.end(),[now](const PreparedObject& row) {
        // Also exclude the bounded same-vehicle estimate during occlusion.
        // Unclassified or stale returns remain in the independent guard.
        return row.lead_footprint || fresh_observed_lead(row.raw,now);
      }),objects.end());
    }
    check_prediction_scene(prediction,scene,false,check_map);
  }
  void check_restored_prediction(const Path& prediction,const Path& coast,
                                 const Json::Value& occupancy,double now,bool check_coast_map=true) const {
    collision_diagnostic=Json::Value();
    const auto scene=prepare_observations(occupancy,now);
    check_prediction_scene(prediction,scene,true);
    check_prediction_scene(coast,scene,true,check_coast_map);
  }
  // Build obstacle-relative Frenet free intervals, then minimize displacement,
  // slope, curvature and curvature change inside them. There is no prescribed
  // passing offset or hold/return station. Front/rear extent enters the forbidden
  // region through the entire ego footprint, not a target-centre crossing test.
  Candidate corridor_candidate(Planner& planner,const Path& base,const std::vector<double>& station,
                               const std::vector<Point>& cloud,const PreparedScene& prepared,
                               double speed,double start,double slope,
                               double clearance,int side,double smooth,double extra,const Path& heading_hint=Path()) const {
    Candidate c;c.reason="generic_corridor_infeasible";
    if(base.size()<6)return c;
    std::vector<double> knots;std::vector<Pose> ref;
    for(size_t j=0;j<base.size();j+=2){knots.push_back(station[j]);ref.push_back(base[j]);}
    if(knots.back()<station.back()-1e-6){knots.push_back(station.back());ref.push_back(base.back());}
    const int n=knots.size();if(n<4)return c;
    std::vector<double> times;
    try {times=prepared.time_dependent?arrival_times(heading_hint.empty()?base:heading_hint,(heading_hint.empty()?base.front():heading_hint.front()),speed,1.6):std::vector<double>(base.size(),0.);}
    catch(const std::exception& e){c.reason=e.what();return c;}
    std::vector<const PreparedObject*> obs;std::vector<bool> blocks;
    const double velocity=std::max(cap-.15,std::abs(speed));
    const double horizon=rolling.enabled?rolling.horizon(speed,cap-.15):std::max(3.,velocity*velocity/(2*.6)+.5*velocity+1.);
    for(const auto& row:prepared.objects) {
      Point lo,hi;forecast_region(row,prepared,0.,lo,hi);
      const Point origin=row.lane_box?lane_point(base.front().xy()):base.front().xy();
      Point gap=(lo-origin).cwiseMax(origin-hi).cwiseMax(Point::Zero());
      if(gap.norm()>horizon)continue;
      bool blocking=false;
      for(size_t j=0;j<base.size() && station[j]<=horizon;++j)
        if(overlap_forecast(base[j],row,lo,hi,clearance)){blocking=true;break;}
      obs.push_back(&row);blocks.push_back(blocking);
    }
    const double solve_limit=max_offset+(heading_hint.empty()?.12:0.);
    Eigen::VectorXd lower=Eigen::VectorXd::Constant(n,-solve_limit+.003),upper=Eigen::VectorXd::Constant(n,solve_limit-.003);
    for(int i=0;i<n;++i) {
      Point t(std::cos(ref[i].yaw),std::sin(ref[i].yaw)),normal(-t.y(),t.x());
      if(knots[i]>horizon+.4)continue;
      for(size_t k=0;k<obs.size();++k) {
        const auto& row=*obs[k];const auto& o=row.raw;
        Point lo,hi,fl,fh;forecast_region(row,prepared,0.,lo,hi);
        // Same receding CV/uncertainty model as path validation. It is a
        // conservative union of now and anticipated arrival, not identity.
        const double arrival=times[std::min(size_t(2*i),times.size()-1)];
        const double limit=(o.has_moved || o.velocity.norm()>.08)?1.6:1.2;
        forecast_region(row,prepared,arrival<=limit?arrival:0.,fl,fh);
        // A moving obstacle occupies its predicted region at arrival, not
        // every position between now and arrival. Current geometry is still
        // checked independently by validation and the live controller guard.
        if(row.lead_measured_hull || o.has_moved || o.velocity.norm()>.08){lo=fl;hi=fh;}
        else {lo=lo.cwiseMin(fl);hi=hi.cwiseMax(fh);}
        // Intersect all four separating-axis inequalities for normal
        // translations of the oriented ego body. This is the exact forbidden
        // d interval at this s and heading, rather than an axis-aligned
        // longitudinal/lateral bounding box that rounds every corner outward.
        double angle=heading_hint.empty()?ref[i].yaw:heading_hint[std::min(size_t(2*i),heading_hint.size()-1)].yaw;
        Point et(std::cos(angle),std::sin(angle)),en(-et.y(),et.x());
        const double gap=clearance+extra,hx=.29+gap/2,hy=.155+gap/2;
        const Point box_t=row.lane_box?lane_tangent:Point(1,0);
        const Point box_n=row.lane_box?lane_normal:Point(0,1);
        Point centre=(lo+hi)/2;
        Point delta=centre.x()*box_t+centre.y()*box_n-ref[i].xy(),half=(hi-lo)/2+Point::Constant(gap/2);
        double forbidden_lo=-INF,forbidden_hi=INF;bool intersects=true;
        auto intersect_axis=[&](Point axis,double relative,double obstacle_radius){
          const double radius=hx*std::abs(et.dot(axis))+hy*std::abs(en.dot(axis))+obstacle_radius;
          const double coefficient=normal.dot(axis);
          if(std::abs(coefficient)<1e-8)return std::abs(relative)<=radius;
          const double low=(relative-radius)/coefficient,high=(relative+radius)/coefficient;
          forbidden_lo=std::max(forbidden_lo,std::min(low,high));
          forbidden_hi=std::min(forbidden_hi,std::max(low,high));
          return forbidden_lo<=forbidden_hi;
        };
        for(Point axis:{box_t,box_n,et,en}) {
          const double radius=half.x()*std::abs(axis.dot(box_t))+half.y()*std::abs(axis.dot(box_n));
          if(!intersect_axis(axis,delta.dot(axis),radius)){intersects=false;break;}
        }
        if(intersects && (row.support.measured_static_support || row.lead_measured_hull)) {
          const auto& hull=row.support.samples;
          const Point advance=row.lead_measured_hull?Point(lo-row.low):Point::Zero();
          auto intersect_hull_axis=[&](Point axis) {
            double support_lo=INF,support_hi=-INF;
            for(auto point:hull) {
              const double projection=(point+advance).dot(axis);
              support_lo=std::min(support_lo,projection);
              support_hi=std::max(support_hi,projection);
            }
            const double padding=gap/2*(std::abs(axis.x())+std::abs(axis.y()));
            return intersect_axis(axis,(support_lo+support_hi)/2-ref[i].xy().dot(axis),
                                  (support_hi-support_lo)/2+padding);
          };
          intersects=intersect_hull_axis(et) && intersect_hull_axis(en);
          for(size_t edge=0;intersects && edge<hull.size();++edge) {
            const Point direction=hull[(edge+1)%hull.size()]-hull[edge];
            const double length=direction.norm();
            if(length>=1e-10)
              intersects=intersect_hull_axis(Point(-direction.y(),direction.x())/length);
          }
        }
        if(!intersects || forbidden_lo>forbidden_hi)continue;
        const int pass=blocks[k]?side:((forbidden_lo+forbidden_hi)>=0?-1:1);
        if(pass>0)lower[i]=std::max(lower[i],forbidden_hi+.002);
        else upper[i]=std::min(upper[i],forbidden_lo-.002);
      }
    }
    // Keep smoothing from needlessly increasing the passing excursion. This
    // cap comes from this scene's required edge, not a fixed offset lattice.
    // Return monotonically to the reference side: do not create a second
    // opposite-side wiggle just to reduce the quadratic jerk cost.
    if(side<0)upper=upper.cwiseMin(Eigen::VectorXd::Constant(n,std::max(0.,start)+.002));
    else lower=lower.cwiseMax(Eigen::VectorXd::Constant(n,std::min(0.,start)-.002));
    const double edge=side<0?std::min(0.,upper.minCoeff()):std::max(0.,lower.maxCoeff());
    if(side<0)lower=lower.cwiseMax(Eigen::VectorXd::Constant(n,std::min(edge-.035,start-.003)));
    else upper=upper.cwiseMin(Eigen::VectorXd::Constant(n,std::max(edge+.035,start+.003)));
    c.terms["corridor_required_edge_m"]=edge;
    auto pin=[&](int i,double value){if(value<lower[i]-1e-8 || value>upper[i]+1e-8)return false;lower[i]=upper[i]=value;return true;};
    if(!pin(0,start))return c;
    if(!finish_after_pass && (!pin(n-1,0) || !pin(n-2,0)))return c;
    Eigen::MatrixXd h=Eigen::MatrixXd::Identity(n,n);
    auto derivative=[&](int order,double weight) {
      for(int i=0;i+order<n;++i) {
        const double step=(knots[i+order]-knots[i])/order;
        Eigen::VectorXd row=Eigen::VectorXd::Zero(n);
        if(order==1){row[i]=-1;row[i+1]=1;}
        if(order==2){row[i]=1;row[i+1]=-2;row[i+2]=1;}
        if(order==3){row[i]=-1;row[i+1]=3;row[i+2]=-3;row[i+3]=1;}
        row/=std::pow(step,order);h.noalias()+=weight*(row*row.transpose());
      }
    };
    derivative(1,.12);derivative(2,.08);derivative(3,smooth);
    Eigen::VectorXd linear=Eigen::VectorXd::Zero(n),boundary=Eigen::VectorXd::Zero(n);
    boundary[0]=-1;boundary[1]=1;
    double step=knots[1]-knots[0],weight=.16/std::pow(step,4);
    h.noalias()+=weight*(boundary*boundary.transpose());linear-=weight*slope*step*boundary;
    Eigen::VectorXd values;int iterations=0;
    if(!corridor_box_qp(h,linear,lower,upper,values,iterations))return c;
    CorridorSpline spline(knots,values,slope);
    double peak=0,integral=0,jerk=0;bool within_offset=true;
    for(size_t i=0;i<base.size();++i) {
      auto q=spline.at(station[i]);
      if(!std::isfinite(q[0]+q[1]+q[2]))return c;
      if(std::abs(q[0])>max_offset+1e-6)within_offset=false;
      c.path.push_back({base[i].x-std::sin(base[i].yaw)*q[0],base[i].y+std::cos(base[i].yaw)*q[0],base[i].yaw});
      if(std::abs(q[0])>std::abs(peak)){peak=q[0];c.transition=station[i];}
      if(i){integral+=q[0]*q[0]*(station[i]-station[i-1]);jerk+=q[2]*q[2]*(station[i]-station[i-1]);}
    }
    if(finish_after_pass) {
      // The QP supplies the entry, but its old reference-return tail is not
      // part of the pass-and-stop objective. Hold the peak passing lane;
      // dense curvature, map and all swept-body checks still run below.
      integral=0.;
      for(size_t i=0;i<c.path.size();++i) {
        if(station[i]>=c.transition) {
          c.path[i].x=base[i].x-std::sin(base[i].yaw)*peak;
          c.path[i].y=base[i].y+std::cos(base[i].yaw)*peak;
        }
        if(i){Point normal(-std::sin(base[i].yaw),std::cos(base[i].yaw));double d=(c.path[i].xy()-base[i].xy()).dot(normal);integral+=d*d*(station[i]-station[i-1]);}
      }
      c.terms["return_required"]=false;c.terms["finish_policy"]="hold_passing_lane";
    }
    for(size_t i=0;i<c.path.size();++i) {
      size_t lo=i?i-1:i,hi=std::min(i+1,c.path.size()-1);Point delta=c.path[hi].xy()-c.path[lo].xy();
      c.path[i].yaw=std::atan2(delta.y(),delta.x());
    }
    c.offset=peak;c.ret=finish_after_pass?0.:station.back()-c.transition;c.jerk=jerk;planner.distances(c,cloud);c.k=curvature(c.path);
    double dense_curvature=0;
    for(size_t j=0;j+2<c.path.size();++j) {
      Point u=c.path[j+1].xy()-c.path[j].xy(),v=c.path[j+2].xy()-c.path[j].xy();
      double denominator=u.norm()*v.norm()*(v-u).norm();
      if(denominator>1e-9)dense_curvature=std::max(dense_curvature,2*std::abs(u.x()*v.y()-u.y()*v.x())/denominator);
    }
    c.terms["dense_maximum_curvature_1pm"]=dense_curvature;
    c.valid=within_offset && dense_curvature<=std::tan(.27)/.25+.03 &&c.k<=std::max(std::tan(.27)/.25+.03,curvature(base)+.03) &&
      std::abs(wrap(c.path.front().yaw-base.front().yaw)-std::atan(slope))<.10 &&
      (finish_after_pass || std::abs(wrap(c.path.back().yaw-base.back().yaw))<.10);
    c.reason=c.valid?"generic_adaptive_corridor":(!within_offset?"generic_corridor_offset_limit":"generic_corridor_curvature_or_heading");
    c.score=integral+.35*c.k+.003*jerk+1.5*std::abs(peak-planner.offset);
    c.terms["planner_geometry"]="obstacle_relative_frenet_corridor";
    c.terms["corridor_side"]=side;c.terms["corridor_qp_iterations"]=iterations;
    c.terms["corridor_extra_reserve_m"]=extra;c.terms["corridor_smoothness"]=smooth;
    c.terms["lateral_squared_integral"]=integral;
    c.terms["corridor_stations"]=Json::Value(Json::arrayValue);
    for(int i=0;i<n;++i){Json::Value q(Json::arrayValue);q.append(knots[i]);q.append(lower[i]);q.append(upper[i]);q.append(values[i]);c.terms["corridor_stations"].append(q);}
    return c;
  }
  std::vector<double> arrival_times(const Path& path,Pose pose,double speed,double horizon=INF,double reference_cap=INF) const {
    Geometry geometry(path,pose,map_speed_feasibility?&a:nullptr,running_floor);
    std::vector<double> times(path.size(),0.);double elapsed=0.,velocity=std::max(0.,std::abs(speed));
    for(size_t i=1;i<path.size();++i) {
      if(elapsed>horizon){times[i]=elapsed;continue;}
      double distance=geometry.arc[i]-std::max(geometry.arc[i-1],geometry.nearest_s);
      if(distance<=0)continue;
      // Nominal bounded-acceleration schedule, not an exact actuator/MPC
      // rollout. Revalidated every scan; actual controller prediction remains
      // an independent admission check.
      double target=std::min(reference_cap,geometry.target(geometry.arc[i],1e6,cap-.15));
      if(hold_terminal_passing_clearance || (path.back().xy()-a.route.back().xy()).norm()<.02) {
        double remaining=std::max(0.,geometry.arc.back()-geometry.arc[i]-.25);
        double terminal=std::max(running_floor,std::sqrt(std::pow(.55*.30,2)+2*.55*remaining)-.55*.30);
        target=std::min(target,terminal);
      }
      double next=target>=velocity?std::min(target,std::sqrt(velocity*velocity+2.*distance))
                                  :std::max(target,std::sqrt(std::max(0.,velocity*velocity-1.1*distance)));
      elapsed+=2*distance/std::max(.05,velocity+next);velocity=next;times[i]=elapsed;
    }
    return times;
  }
  Candidate plan(Planner& planner,Pose pose,double source,double speed,bool allow_search=true) {
    return plan_occupancies(planner,pose,source,speed,snapshot(),preferred_gap,allow_search);
  }
  Candidate plan_occupancies(Planner& planner,Pose pose,double source,double speed,const Json::Value& input_occupancy,double clearance=.14,bool allow_search=true,double search_deadline=-1,
                             const Pose* scan_pose=nullptr) {
    Json::Value scene_occupancy=input_occupancy;
    if(stationary_scene && scene_occupancy.isArray())for(auto& o:scene_occupancy){o["vx"]=0.;o["vy"]=0.;o["has_moved"]=false;o["fixed_world"]=true;}
    const Json::Value& occupancy=stationary_scene?scene_occupancy:input_occupancy;
    if(search_deadline<0)search_deadline=mono()+(rolling.enabled?rolling.search_budget:.20);
    const double stage_deadline=clearance>.080001?std::min(search_deadline,mono()+.10):search_deadline;
    if(!occupancy.isArray() || occupancy.size()>128)throw std::runtime_error("occupancy_missing");
    planner.nearest(pose);planner.candidates.clear();
    Path base(a.route.begin()+planner.progress,a.route.end());
    std::vector<double> s{0};for(size_t i=1;i<base.size();++i)s.push_back(s.back()+(base[i].xy()-base[i-1].xy()).norm());
    if(base.size()<2){Candidate c;c.valid=true;c.reason="generic_terminal";c.path=base;return c;}
    Pose b=base.front();double start=(pose.xy()-b.xy()).dot(Point(-std::sin(b.yaw),std::cos(b.yaw)));
    double slope=std::tan(clip(wrap(pose.yaw-b.yaw),-.6,.6));
    // All measured points, including nonconfirmed and small clusters, constrain
    // geometry. Predictive body checks below carry unseen extent and motion.
    std::vector<Point> cloud;
    // Preview is a forecast offset, not additional sensor age. Keep the
    // existing advance while admitting priors against current source time.
    const auto prepared=prepare_observations(occupancy,source+.30,source);
    bool has_moving_occupancy=false;for(const auto& row:prepared.objects)has_moving_occupancy|=!row.is_static;
    // Receding local obstacle horizon, longer than a conservative complete
    // stop plus transport and replanning allowance. All occupancies remain
    // available to the independent controller prediction/coast guard.
    const double planning_speed=std::max(cap-.15,std::abs(speed));
    const double local_distance=rolling.enabled?rolling.horizon(speed,cap-.15):std::max(3.0,planning_speed*planning_speed/(2*.6)+.5*planning_speed+1.0);
    for(const auto& row:prepared.objects) {
      const auto& o=row.raw;Point lo,hi;Point ego=pose.xy();
      if(row.lead_footprint || row.lead_measured_hull) {
        forecast_region(row,prepared,0.,lo,hi);
        if(row.lane_box)ego=lane_point(ego);
      } else bounds(o,source,0,lo,hi);
      Point gap=(lo-ego).cwiseMax(ego-hi).cwiseMax(Point::Zero());
      const bool static_support=(row.lead_footprint || row.lead_measured_hull)?row.is_static:
          o.hazard || (!o.has_moved && o.velocity.norm()<=.08);
      if(gap.norm()<=local_distance && static_support) {
        if(row.lane_box) {
          lo=row.lane_low;hi=row.lane_high;
          for(Point p:{lo,hi,Point(lo.x(),hi.y()),Point(hi.x(),lo.y()),Point((lo+hi)/2)})
            cloud.push_back(p.x()*lane_tangent+p.y()*lane_normal);
        } else if(o.measured_static_support || row.lead_measured_hull)
          cloud.insert(cloud.end(),o.samples.begin(),o.samples.end());
        else for(Point p:{lo,hi,Point(lo.x(),hi.y()),Point(hi.x(),lo.y()),Point((lo+hi)/2)})cloud.push_back(p);
      }

    }
    const double lead_front_now=straight_route && route_aligned_opponent_prior?
        lead_front_for_return(prepared,source):-INF;
    const Pose& clearance_pose=scan_pose?*scan_pose:pose;
    const double angle=wrap(clearance_pose.yaw-a.route.front().yaw);
    const double ego_rear=clearance_pose.xy().dot(lane_tangent)-.29*std::abs(std::cos(angle))-.155*std::abs(std::sin(angle));
    const double rear_gap=ego_rear-lead_front_now;
    constexpr double return_clearance=.01;
    const bool return_clear=std::isfinite(rear_gap) && rear_gap>=return_clearance;
    if(return_clear && finish_after_pass && std::abs(incumbent_offset)>.10 &&
       std::abs(start)>.10 && start*incumbent_offset>0.)
      pass_clearance_confirmed=true;
    auto validate=[&](Candidate c,bool held=false) {
      const double required_gap=held?.08:clearance;
      if(!c.valid)return c;
      try {
        const double reference_cap=std::min(c.terms.get("following_speed_cap_mps",2.).asDouble(),
                                            c.terms.get("passing_speed_cap_mps",2.).asDouble());
        const auto times=arrival_times(c.path,pose,speed,1.6,reference_cap);
        struct Sample {Pose pose;double along,f;size_t index;};
        std::vector<Sample> samples;samples.reserve(4*c.path.size());
        double distance=0;size_t nearest=0;double best=INF;
        for(size_t j=0;j<c.path.size();++j)if((c.path[j].xy()-pose.xy()).norm()<best){best=(c.path[j].xy()-pose.xy()).norm();nearest=j;}
        if(best>.23)throw std::runtime_error("generic_path_deviation");
        for(size_t j=nearest;j<c.path.size();++j) {
          Pose previous=j>nearest?c.path[j-1]:c.path[j];
          const double segment=(c.path[j].xy()-previous.xy()).norm();
          const int steps=std::max(1,int(std::ceil(segment/.02)));
          for(int k=0;k<=steps;++k) {
            const double f=double(k)/steps;
            Pose q{previous.x+f*(c.path[j].x-previous.x),previous.y+f*(c.path[j].y-previous.y),previous.yaw+f*wrap(c.path[j].yaw-previous.yaw)};
            const double along=distance+f*segment;
            if(rolling.enabled && along>local_distance+1e-9)continue;
            const double reserve=body_map_reserve(a,q);
            if(reserve<0)throw std::runtime_error("generic_full_body_map");
            if(!held && along>=.4 && reserve<(prefer_overtake?.02:.06))throw std::runtime_error("generic_tracking_map_reserve");
            if(along<=local_distance)check_prepared_obstacles(q,prepared,0,required_gap,SceneGroup::Static);
            samples.push_back({q,along,f,j});
          }
          distance+=segment;
        }
        for(const auto& sample:samples) {
          size_t j=sample.index;const double t=j>nearest?times[j-1]+sample.f*(times[j]-times[j-1]):0.;
          if(t<=1.2)check_prepared_obstacles(sample.pose,prepared,t,required_gap,SceneGroup::All,sample.along<=local_distance);
          else if(t<=1.6)check_prepared_obstacles(sample.pose,prepared,t,required_gap,SceneGroup::Moving);
        }
      }catch(const std::exception& e){c.valid=false;c.reason=e.what();
        if(c.reason=="generic_predicted_occupancy_conflict")c.terms["collision_diagnostic"]=collision_diagnostic;
      }
      if(rolling.enabled) {
        double nearest_arc=0.,total=0.,near_distance=INF;
        for(size_t k=0;k<c.path.size();++k){if(k)total+=(c.path[k].xy()-c.path[k-1].xy()).norm();double d=(c.path[k].xy()-pose.xy()).squaredNorm();if(d<near_distance){near_distance=d;nearest_arc=total;}}
        c.terms["rolling_planning"]=true;c.terms["local_validation_horizon_m"]=local_distance;
        c.terms["validated_through_path_s_m"]=std::min(total,nearest_arc+local_distance);
        c.terms["route_endpoint_fully_checked"]=total-nearest_arc<=local_distance;
        c.terms["stop_distance_required_m"]=rolling.stop_distance(speed);
        c.terms["planning_search_budget_ms"]=rolling.search_budget*1000.;
        c.terms["rolling_acceleration_bound_mps2"]=rolling.acceleration;
        c.terms["unvalidated_tail_is_geometry_only"]=total-nearest_arc>local_distance;
      }
      c.terms["generic_required_body_gap_m"]=required_gap;
      c.terms["generic_held_path"]=held;
      return c;
    };
    auto screen_seed=[&](Candidate c) {
      if(!rolling.enabled || c.path.size()<2)return c;
      if(c.reason!="static_clearance" && c.reason!="obstacle_footprint" && c.reason!="obstacle_clearance")return c;
      Candidate prefix=c;prefix.path.clear();double length=0.;
      for(size_t k=0;k<c.path.size();++k){if(k)length+=(c.path[k].xy()-c.path[k-1].xy()).norm();if(length>local_distance)break;prefix.path.push_back(c.path[k]);}
      planner.distances(prefix,cloud);c.stat=prefix.stat;c.obs=prefix.obs;c.footprint=prefix.footprint;c.collision=prefix.collision;
      double curvature_limit=std::max(std::tan(.27)/.25+.03,curvature(base)+.03);
      c.valid=c.stat>=.25 && !c.collision && c.obs>=.15 && c.k<=curvature_limit;
      if(c.valid)c.reason="rolling_seed_prefix";
      return c;
    };
    Candidate best;best.reason="generic_no_feasible_path";
    double follow_cap=INF,pass_required=0.;
    const double cruise=cap-.15;
    Point forward_axis(std::cos(b.yaw),std::sin(b.yaw));
    for(const auto& row:prepared.objects){
      const auto& o=row.raw;if(o.hazard || !o.has_moved)continue;
      Point delta=.5*(o.lo+o.hi)-pose.xy();
      double forward=delta.dot(forward_axis),lateral=std::abs(delta.dot(Point(-forward_axis.y(),forward_axis.x())));
      double lead_speed=o.velocity.dot(forward_axis);
      if(forward<=0 || forward>local_distance || lateral>.55 || lead_speed<.45)continue;
      double required=cruise*(forward+.60)/std::max(.05,cruise-lead_speed)+1.8+cruise*cruise/(2*.6)+.30*cruise;
      if(s.back()<required){follow_cap=std::min(follow_cap,std::max(running_floor,lead_speed));pass_required=std::max(pass_required,required);}
    }
    // An open route also needs room to return AND stop. If that complete
    // maneuver cannot fit, establish following early, while braking is still
    // feasible; do not wait for the controller's collision guard to intervene.
    if(!prefer_overtake && std::isfinite(follow_cap) && !incumbent_terms.isMember("following_speed_cap_mps")){
      for(double length:{2.4,1.8,1.2}){
        auto c=planner.make(0,length,1.8,start,slope,0,base,s,cloud,-INF);
        c.terms["following_speed_cap_mps"]=follow_cap;
        c.terms["complete_pass_required_m"]=pass_required;
        c.terms["route_remaining_m"]=s.back();
        c.terms["planner_geometry"]="reference_following_insufficient_pass_runway";
        c=validate(screen_seed(c));planner.candidates.push_back(c);
        if(c.valid){best=c;break;}
      }
    }
    if(!best.valid && allow_search && pass_clearance_confirmed && std::abs(start)>.10 &&
       !incumbent_terms.get("return_after_confirmed_pass",false).asBool()) {
      const double longest=rolling.adapt_return_to_route_end?std::min(3.6,s.back()-.05):3.6;
      for(double entry=std::min(1.4,longest);entry>=1.2;) {
        if(mono()>=stage_deadline || entry>s.back())break;
        auto c=planner.make(0,entry,1.8,start,slope,0,base,s,cloud,-INF);
        c.terms["return_after_confirmed_pass"]=true;
        c.terms["chosen_return_transition_m"]=entry;
        c=validate(screen_seed(c));planner.candidates.push_back(c);
        if(c.valid){c.reason="generic_return_after_confirmed_pass";best=c;break;}
        if(entry>=longest)break;
        entry=std::min(longest,entry+.20);
      }
    }
    double lead_along_speed=-1.;
    if(prefer_overtake && finish_after_pass && !return_clear && std::abs(start)>.15) {
      for(const auto& row:prepared.objects) {
        if(!is_lead_track(row.original) || !row.raw.has_moved)continue;
        const Point relative=.5*(row.raw.lo+row.raw.hi)-pose.xy();
        const double ahead=relative.dot(forward_axis);
        if(ahead<-.65 || ahead>local_distance)continue;
        lead_along_speed=clip(row.raw.velocity.dot(forward_axis),0.,cruise);
        break;
      }
    }
    const double continuation_delta=.45;
    const double passing_cap=clip(lead_along_speed+continuation_delta,running_floor,cruise);
    bool unmeasured_lead_blocks_incumbent=false;
    if(!best.valid && !incumbent.empty() && !(prefer_overtake && (incumbent_terms.isMember("following_speed_cap_mps") || (!finish_after_pass && has_moving_occupancy && !incumbent_moving_scene) || (std::isfinite(follow_cap) && std::abs(incumbent_offset)<.01)))) {
      Candidate c;c.valid=true;c.reason="generic_revalidated_path";c.path=incumbent;c.offset=incumbent_offset;c.transition=incumbent_entry;c.ret=incumbent_return;c.score=incumbent_score;c.terms=incumbent_terms;
      // Trim passed segments before validation; never bypass a new obstacle.
      size_t near=0;double d=INF;for(size_t k=0;k<c.path.size();++k)if((c.path[k].xy()-pose.xy()).norm()<d){near=k;d=(c.path[k].xy()-pose.xy()).norm();}
      const bool previously_retimed=c.terms.isMember("passing_speed_cap_mps");
      const double previous_cap=c.terms.get("passing_speed_cap_mps",cruise).asDouble();
      // A speed cap validates arrival times for one scene. On a fresh search,
      // try cruise timing on the same lane before carrying a reduced cap forward.
      if(previously_retimed && allow_search)c.terms["passing_speed_cap_mps"]=cruise;
      c.path.erase(c.path.begin(),c.path.begin()+near);planner.distances(c,cloud);c.k=curvature(c.path);c=validate(c,true);planner.candidates.push_back(c);
      if(lead_only_motion_prediction && std::abs(speed)>.05 &&
         c.reason=="generic_predicted_occupancy_conflict") {
        const auto& blocker=c.terms["collision_diagnostic"]["occupancy"];
        const auto shape=c.terms["collision_diagnostic"].get("shape_model","").asString();
        unmeasured_lead_blocks_incumbent=is_lead_track(blocker) &&
          shape!="straight_lead_body_footprint" && shape!="straight_lead_measured_hull" &&
          blocker.get("lead_speed_interval_required",false).asBool();
      }
      // A geometry validated at full cruise can fail only in timing as the
      // lead moves. Before searching another homotopy, retime the very same
      // trimmed lane at a positive closing speed; recheck all predictions.
      if(!c.valid && allow_search && (previously_retimed || (lead_along_speed>=0. && start*c.offset>0.)) &&
         c.reason=="generic_predicted_occupancy_conflict" && mono()<search_deadline) {
        c.valid=true;c.reason="generic_retimed_pass_continuation";
        c.terms["passing_speed_cap_mps"]=lead_along_speed>=0.?passing_cap:previous_cap;
        c.terms.removeMember("collision_diagnostic");
        c=validate(c,true);planner.candidates.push_back(c);
      }
      if(c.valid && c.path.size()>=2)best=c;
    }
    // After moving out of the reference lane, test a pass on that same side
    // before choosing a return or an opposite-side approach. Rebuild from
    // the current pose/heading, since the previous path may have been valid
    // for an earlier view of the lead. Use the usual admission checks.
    if(!best.valid && allow_search && lead_along_speed>=0. && start<0.) {
      constexpr double side=-1.;
      const double lane=std::min(max_offset,std::max(std::abs(start),
          incumbent_offset*side>0.?std::abs(incumbent_offset):0.));
      for(double shift:{0.,.06,-.06,.12,-.12}) {
        const double width=lane+shift;
        if(width<.15 || width>max_offset)continue;
        for(double entry:{1.2,1.8}) {
          if(mono()>=stage_deadline || best.valid)break;
          auto c=planner.make(side*width,entry,1.8,start,slope,0.,base,s,cloud,INF,0.,true);
          c=screen_seed(c);
          c.terms["planner_geometry"]="same_side_pass_continuation";
          for(double candidate_cap:{cruise,passing_cap}) {
            c.terms["passing_speed_cap_mps"]=candidate_cap;
            Candidate trial=validate(c);planner.candidates.push_back(trial);
            if(trial.valid){best=std::move(trial);break;}
            if(trial.reason!="generic_predicted_occupancy_conflict" || mono()>=stage_deadline)break;
          }
        }
        if(best.valid || mono()>=stage_deadline)break;
      }
    }
    // Retain a valid selected path to prevent moving the departure/return
    // points every scan. Replan either side only when it becomes invalid.
    if(!best.valid && allow_search) {
      auto follow=planner.make(0,1.8,1.8,start,slope,0,base,s,cloud,-INF);
      follow=validate(screen_seed(follow));planner.candidates.push_back(follow);
      if(follow.valid && !(prefer_overtake && std::isfinite(follow_cap)))best=follow;
      // Smooth feasible seeds are computed from obstacle edges, never a
      // fixed lateral-offset list. They also supply feasible alternatives when
      // a convex heading linearization fails in a close-start configuration.
      // Full-body overlap defines the trailing release, including ego rear.
      double release=-INF,first_blocking=INF,right_edge=0;bool blocking=false,lane_edge=false;
      // This is a timing heuristic on the ORIGINAL reference frame. Detour
      // offset is not a reference-tracking error; actual candidate tracking
      // and swept-body checks still use the real pose below.
      const auto reference_times=prepared.time_dependent?arrival_times(base,base.front(),speed,1.6):std::vector<double>(base.size(),0.);
      for(const auto& row:prepared.objects) {
        const auto& o=row.raw;Point measured_lo,measured_hi;forecast_region(row,prepared,0.,measured_lo,measured_hi);
        const double horizon=(o.has_moved || o.velocity.norm()>.08)?1.6:1.2;
        for(size_t j=0;j<base.size() && s[j]<=local_distance;++j) {
          Point lo=measured_lo,hi=measured_hi;
          if(reference_times[j]<=horizon) {
            Point future_lo,future_hi;
            // Include the same predictive support used by validation, plus a
            // small arrival-time allowance for the longer outbound path.
            forecast_region(row,prepared,std::min(horizon,reference_times[j]+.20),future_lo,future_hi);
            if(row.lead_footprint) {lo=future_lo;hi=future_hi;}
            else {lo=lo.cwiseMin(future_lo);hi=hi.cwiseMax(future_hi);}
          }
          if(overlap_forecast(base[j],row,lo,hi,clearance)) {
            blocking=true;release=std::max(release,s[j]);first_blocking=std::min(first_blocking,s[j]);
            const Pose centre=row.lane_box?lane_pose(base[j]):base[j];
            const Point normal(-std::sin(centre.yaw),std::cos(centre.yaw));
            lane_edge|=row.lane_box;
            const auto consider_edge=[&](const Point& point) {
              const double edge=(point-centre.xy()).dot(normal);
              right_edge=std::min(right_edge,edge-.155-clearance);
            };
            if(row.lead_measured_hull) {
              const Point advance=lo-row.low;
              for(const auto& point:row.support.samples)consider_edge(point+advance);
            } else for(Point corner:{lo,hi,Point(lo.x(),hi.y()),Point(hi.x(),lo.y())})consider_edge(corner);
          }
        }
      }
      // A moving pass must keep its lateral lane until the entire ego body
      // clears the lead at the estimated catch time. Static swept overlap
      // alone releases the lane too early for a moving opponent.
      if(prefer_overtake && blocking)for(const auto& row:prepared.objects) {
        const auto& o=row.raw;if(o.hazard || !o.has_moved || !o.straight_lead)continue;
        Point axis(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
        Point centre=.5*(o.lo+o.hi);double lead_speed=o.velocity.dot(axis);
        double ahead=(centre-pose.xy()).dot(axis);
        if(ahead<-.65 || ahead>local_distance || lead_speed<.08)continue;
        double pass_speed=std::min(cap-.15,std::max(1.2,speed));
        double catch_time=std::max(0.,ahead+.60)/std::max(.15,pass_speed-lead_speed);
        Point clear_position=centre+o.velocity*catch_time+.60*axis;
        double best_distance=INF,clear_station=0.;
        for(size_t j=0;j<base.size();++j) {
          double distance=(base[j].xy()-clear_position).squaredNorm();
          if(distance<best_distance){best_distance=distance;clear_station=s[j];}
        }
        release=std::max(release,clear_station);
      }
      const double seed_deadline=!has_moving_occupancy?stage_deadline:std::min(stage_deadline,mono()+.35*std::max(0.,stage_deadline-mono()));
      std::vector<double> seed_offsets;
      // This straight two-car trial uses the right passing lane.
      const std::array<int,1> side_order{{-1}};
      // The same wide lead forecast can reject several variants of a seed.
      // Spend the replacement budget on the free corridor in that case.
      if(blocking && allow_envelope_seeds && !unmeasured_lead_blocks_incumbent)for(int side:side_order)for(double reserve:{seed_reserve,seed_reserve+.04,seed_reserve+.08,seed_reserve+.13}) {
        if(best.valid || mono()>=seed_deadline)break;
        const double edge=right_edge;
        if(std::abs(edge)>max_offset)continue;
        const double d=side*std::min(max_offset,std::abs(edge)+reserve);
        if(std::any_of(seed_offsets.begin(),seed_offsets.end(),[&](double previous){return std::abs(previous-d)<1e-6;}))continue;
        seed_offsets.push_back(d);
        const double approach=clip(first_blocking-.15,.9,1.8);
        std::vector<double> entries=gentle_departure?std::vector<double>{2.1,1.8,1.5}:std::vector<double>{approach};
        if(gentle_departure) {if(std::none_of(entries.begin(),entries.end(),[&](double x){return std::abs(x-approach)<.01;}))entries.push_back(approach);}
        else for(double length:{1.8,1.5,2.1})if(std::abs(length-approach)>.01)entries.push_back(length);
        if(rolling.preferred_departure>0.) {
          entries.erase(std::remove_if(entries.begin(),entries.end(),[&](double length) {
            return std::abs(length-rolling.preferred_departure)<.01;
          }),entries.end());
          entries.insert(entries.begin(),rolling.preferred_departure);
        }
        for(double entry:entries)for(double back:{1.8,1.5,2.1}) {
          if(best.valid || mono()>=seed_deadline)break;
          // Finish the outbound transition just before the first swept-body
          // overlap, rather than departing from ego as soon as an object is seen.
          // Preserve initial offset while settling heading during the wait.
          const double delay=std::max(0.,first_blocking-.15-entry);
          if(!finish_after_pass && std::max(delay+entry,release+.10)+back>s.back())continue;
          // Reach the reserved side before the terminal coast region.
          const double departure=delay;
          auto c=planner.make(d,entry,back,start,slope,0,base,s,cloud,finish_after_pass?INF:release-.15,departure,finish_after_pass);
          c.terms["return_required"]=!finish_after_pass;
          // The envelope seed is merely a candidate; dense curvature and
          // exact swept-body checks are identical to the optimized paths.
          double dense=0;
          for(size_t j=0;j+2<c.path.size();++j) {
            Point u=c.path[j+1].xy()-c.path[j].xy(),v=c.path[j+2].xy()-c.path[j].xy();
            double den=u.norm()*v.norm()*(v-u).norm();
            if(den>1e-9)dense=std::max(dense,2*std::abs(u.x()*v.y()-u.y()*v.x())/den);
          }
          if(dense>std::tan(.27)/.25+.03){c.valid=false;c.reason="generic_corridor_curvature_or_heading";}
          c.terms["planner_geometry"]="obstacle_relative_envelope_seed";
          c.terms["lane_aligned_lead_envelope"]=lane_edge;
          c.terms["corridor_required_edge_m"]=edge;c.terms["corridor_extra_reserve_m"]=reserve;
          c.terms["dense_maximum_curvature_1pm"]=dense;c.terms["return_start_s"]=std::max(delay+entry,release+.10);
          c.terms["departure_s"]=departure;c.terms["first_blocking_s"]=first_blocking;
          c.terms["chosen_departure_transition_m"]=entry;
          double area=0;
          for(size_t j=1;j<c.path.size();++j) {
            Point normal(-std::sin(base[j].yaw),std::cos(base[j].yaw));
            double offset=(c.path[j].xy()-base[j].xy()).dot(normal);area+=offset*offset*(s[j]-s[j-1]);
          }
          c.score=area+.35*c.k+.003*c.jerk+1.5*std::abs(d-planner.offset);
          c=validate(screen_seed(c));planner.candidates.push_back(c);
          if(c.valid && (!best.valid || c.score<best.score))best=c;
        }
      }
      // Both homotopies are solved against measured obstacle envelopes.
      // Smoothness/reserve change feasibility, never prescribe the pass d.
      if(!best.valid)for(int side:side_order)for(double smooth:{.003,.012,.04})for(double extra:{0.,.025}) {
        if(mono()>=stage_deadline || (unmeasured_lead_blocks_incumbent && best.valid))break;
        auto c=corridor_candidate(planner,base,s,cloud,prepared,speed,start,slope,clearance,side,smooth,extra);
        // Two sequential convex refinements account for the yaw caused by
        // the previous smooth solution. Only a fresh exact body check can
        // accept an iterate; convergence alone never grants motion.
        for(int refinement=0;refinement<3;++refinement) {
          Path hint=c.path;c=validate(screen_seed(c));planner.candidates.push_back(c);
          if(c.valid && (!best.valid || c.score<best.score))best=c;
          if(hint.empty() || refinement==2 || mono()>=stage_deadline ||
             (unmeasured_lead_blocks_incumbent && best.valid))break;
          c=corridor_candidate(planner,base,s,cloud,prepared,speed,start,slope,clearance,side,smooth,extra,hint);
          c.terms["corridor_heading_refinement"]=refinement+1;
        }
      }
    }
    // A short/narrow section may admit following but no complete pass-and-
    // return. Try a lower-speed return to the reference, not an ever-wider
    // mandatory pass. This is generic longitudinal following, with no ID lock.
    if(!best.valid && allow_search && mono()<search_deadline){
      double following=INF;Point tangent(std::cos(b.yaw),std::sin(b.yaw));
      for(const auto& row:prepared.objects){
        const auto& o=row.raw;if(o.hazard || !o.has_moved)continue;
        Point delta=.5*(o.lo+o.hi)-pose.xy();double forward=delta.dot(tangent);
        double longitudinal=o.velocity.dot(tangent);
        if(forward>0 && forward<local_distance && longitudinal>=.45)
          following=std::min(following,std::max(running_floor,longitudinal));
      }
      if(std::isfinite(following))for(double length:{2.4,1.8,1.2}){
        auto c=planner.make(0,length,1.8,start,slope,0,base,s,cloud,-INF);
        c.terms["following_speed_cap_mps"]=following;
        c.terms["planner_geometry"]="reference_return_with_dynamic_following";
        c=validate(screen_seed(c));planner.candidates.push_back(c);
        if(c.valid){c.reason="generic_following_fallback";best=c;break;}
      }
    }
    // A partly visible lead can expose more of its side as ego approaches.
    // Prepare lateral clearance upstream when the chosen passing lane is
    // tight against the measured outline. Only the straight-race profile
    // supplies this longitudinal prior. Keep the validated lane as fallback.
    if(best.valid && allow_search && prefer_overtake && finish_after_pass &&
       route_aligned_opponent_prior && !return_clear && std::abs(best.offset)>.15 &&
       !best.terms.isMember("passing_shoulder_m") &&
       !best.terms.isMember("following_speed_cap_mps") && mono()<search_deadline) {
      const Point axis(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
      const Point normal(-axis.y(),axis.x());
      const bool straight=std::all_of(base.begin(),base.end(),[&](const Pose& q){
        return std::abs(wrap(q.yaw-a.route.front().yaw))<.06;
      });
      if(straight)for(const auto& row:prepared.objects) {
        const auto& lead=row.raw;
        if(!is_lead_track(row.original) || !lead.has_moved || lead.hazard)continue;
        const Point centre=.5*(lead.lo+lead.hi);
        const double lead_s=centre.dot(axis), ahead=lead_s-pose.xy().dot(axis);
        if(ahead<.65 || ahead>local_distance)continue;
        const double side=std::copysign(1.,best.offset);
        const auto adjacent=std::min_element(best.path.begin(),best.path.end(),[&](const Pose& q,const Pose& r){
          return std::abs(q.xy().dot(axis)-lead_s)<std::abs(r.xy().dot(axis)-lead_s);
        });
        const double ego_extent=.155*std::abs(std::cos(adjacent->yaw-a.route.front().yaw))+
                                .29*std::abs(std::sin(adjacent->yaw-a.route.front().yaw));
        const Point half_extent=.5*(lead.hi-lead.lo);
        const double gap=side*(adjacent->xy()-centre).dot(normal)-ego_extent-normal.cwiseAbs().dot(half_extent);
        if(gap>=preferred_gap+.10)break;
        const double begin=std::max(best.path.front().xy().dot(axis),lead_s-2.25);
        const double release=lead_s+1.60;
        const auto ramp=quintic(0.,0.,0.,1.,1.);
        for(double reserve:{.12,.08}) {
          if(mono()>=search_deadline)break;
          Candidate c=best;
          double peak=0.;
          for(auto& q:c.path) {
            const double station=q.xy().dot(axis);
            const double out=eval(ramp,clip((station-begin)/1.45,0.,1.)).first;
            const double back=eval(ramp,clip((station-release)/1.40,0.,1.)).first;
            const double shift=side*reserve*out*(1.-back);
            q.x+=shift*normal.x();q.y+=shift*normal.y();
            peak=std::max(peak,side*(q.xy()-a.route.front().xy()).dot(normal));
          }
          if(peak>max_offset)continue;
          for(size_t k=0;k<c.path.size();++k) {
            const Point heading=c.path[std::min(k+1,c.path.size()-1)].xy()-c.path[k?k-1:k].xy();
            c.path[k].yaw=std::atan2(heading.y(),heading.x());
          }
          c.k=curvature(c.path);
          if(c.k>std::tan(.27)/.25+.03)continue;
          planner.distances(c,cloud);
          c.offset=side*peak;
          c.terms["passing_shoulder_m"]=reserve;
          c.terms["measured_lead_body_gap_before_shaping_m"]=gap;
          c.terms["dense_maximum_curvature_1pm"]=c.k;
          c=validate(c);
          planner.candidates.push_back(c);
          if(c.valid){best=std::move(c);break;}
        }
        break;
      }
    }
    if(!best.valid && allow_search && clearance>.080001)
      return plan_occupancies(planner,pose,source,speed,occupancy,.08,true,search_deadline,scan_pose);
    best.terms["search_budget_exhausted"]=!best.valid && mono()>=search_deadline;
    if(!best.valid && mono()>=search_deadline)best.reason="generic_search_budget_exhausted";
    incumbent_moving_scene=has_moving_occupancy;
    best.terms["race_overtake_priority"]=prefer_overtake;
    best.terms["corridor_first_for_unmeasured_lead"]=unmeasured_lead_blocks_incumbent;
    best.terms["coarse_pass_runway_advisory_m"]=pass_required;
    best.terms["arrival_time_policy"]="shared_controller_geometry_speed_limits";
    best.terms["terminal_rear_catchup_check"]=false;
    best.terms["pass_rear_clearance_confirmed"]=pass_clearance_confirmed;
    best.terms["pass_return_minimum_rear_gap_m"]=return_clearance;
    if(std::isfinite(rear_gap)) {
      const double origin=a.route.front().xy().dot(lane_tangent);
      best.terms["pass_return_rear_gap_m"]=rear_gap;
      best.terms["pass_return_ego_rear_s_m"]=ego_rear-origin;
      best.terms["pass_return_lead_front_s_m"]=lead_front_now-origin;
      best.terms["pass_return_pose_at_scan"]=scan_pose!=nullptr;
    }
    if(best.valid) {
      if(incumbent.empty() || std::abs(best.offset-incumbent_offset)>1e-6)++planner.switches;
      incumbent=best.path;incumbent_offset=best.offset;incumbent_entry=best.transition;incumbent_return=best.ret;incumbent_score=best.score;incumbent_terms=best.terms;
      planner.offset=best.offset;planner.mode=best.terms.isMember("following_speed_cap_mps")?"FOLLOWING_OBSTACLE":(std::abs(best.offset)>.01?"AVOIDING":"FOLLOWING");
      planner.switch_reason=best.reason;best.reason="generic_validated";
    } else {planner.mode="BLOCKED";incumbent.clear();}
    return best;
  }
};
} // namespace frenet
