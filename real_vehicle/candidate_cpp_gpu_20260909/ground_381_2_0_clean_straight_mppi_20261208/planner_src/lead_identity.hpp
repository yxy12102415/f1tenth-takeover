#pragma once
#include "tracked_occupancy.hpp"
#include "lead_body_reference.hpp"
#include "straight_motion_gate.hpp"
namespace frenet {
// Associate a lead for the controlled straight trial. Collision geometry and
// motion classification remain owned by DynamicMemory when identity is uncertain.
class LeadIdentity {
 friend struct LeadIdentityProbeAccess;
 const Assets& a;
 struct Projection {double s,d;Point t;};
 struct Candidate {std::vector<int> indices;Point center;double error,cost;std::string view;bool same_track;};
 struct Sample {double stamp,s,d;Point center;};
 std::vector<std::pair<std::string,std::vector<Point>>> templates;
 bool active=false,locked=false,aligned=true,straight_trial=false;
 Point world_velocity=Point::Zero();
 std::vector<int> associated_ids;
 bool last_straight_accepted=false,last_straight_geometry=false;
 StraightMotionGate straight_gate;
 bool body_reference_enabled=false,last_body_valid=false,last_body_observed=false;
 bool rear_fov_prediction_enabled=false;
 Point body_centre=Point::Zero(),last_support=Point::Zero();
 bool has_support=false;
 double last_motion_fit=-INF;
 double length=.23,width=.30,min_ahead=.6,max_ahead=3.3,max_d=.65,shape_limit=.06;
 int confirmation_frames=3;
 double straight_hold=.4;
 double stamp=-INF,s=0,d=0,v=0,route_v=0,vd=0,pending_stamp=-INF,pending_seen=-INF,last_input=-INF;
 int pending_count=0;Point pending_center=Point::Zero();
 std::vector<int> pending_ids;
 std::deque<Sample> history;Json::Value diagnostic;
 Projection project(Point q) const {
  double best=INF;Projection p{};
  for(size_t j=1;j<a.route.size();++j){Point e=a.route[j].xy()-a.route[j-1].xy();double f=clip((q-a.route[j-1].xy()).dot(e)/e.squaredNorm(),0.,1.);Point foot=a.route[j-1].xy()+f*e;double dist=(q-foot).squaredNorm();if(dist<best){best=dist;Point t=e.normalized();p={a.arc[j-1]+f*e.norm(),(q-foot).dot(Point(-t.y(),t.x())),t};}}
  return p;
 }
 Point at(double station,double offset) const {
  station=clip(station,0.,a.arc.back());size_t h=std::min(a.route.size()-1,size_t(std::upper_bound(a.arc.begin(),a.arc.end(),station)-a.arc.begin()));size_t l=h?h-1:0;Point t=(a.route[h].xy()-a.route[l].xy()).normalized();double f=h==l?0.:(station-a.arc[l])/(a.arc[h]-a.arc[l]);return a.route[l].xy()+f*(a.route[h].xy()-a.route[l].xy())+offset*Point(-t.y(),t.x());
 }
 static Point low(const Json::Value& o){return {o["xmin"].asDouble(),o["ymin"].asDouble()};}
 static Point high(const Json::Value& o){return {o["xmax"].asDouble(),o["ymax"].asDouble()};}
 static std::vector<Point> principal(std::vector<Point> p){
  if(p.size()<3)return p;std::vector<bool> used(p.size());std::vector<int> best;
  for(size_t i=0;i<p.size();++i)if(!used[i]){std::vector<int> group{int(i)};used[i]=true;for(size_t k=0;k<group.size();++k)for(size_t j=0;j<p.size();++j)if(!used[j]&&(p[j]-p[group[k]]).squaredNorm()<=.085*.085){used[j]=true;group.push_back(j);}if(group.size()>best.size())best=group;}
  std::vector<Point> out;for(auto k:best)out.push_back(p[k]);return out;
 }
 std::pair<double,std::string> match(std::vector<Point> points) const {
  points=principal(std::move(points));if(points.size()<6)return {INF,""};Point mean=Point::Zero();for(auto p:points)mean+=p;mean/=points.size();for(auto& p:points)p-=mean;
  std::vector<Point> small;for(size_t i=0;i<points.size();i+=std::max(size_t(1),points.size()/48))small.push_back(points[i]);points=std::move(small);
  std::pair<double,std::string> best{INF,""};
  for(const auto& entry:templates)for(int r=0;r<16;++r){double angle=r*3.141592653589793/8,c=std::cos(angle),ss=std::sin(angle);std::vector<Point> q;for(auto p:entry.second)q.emplace_back(c*p.x()-ss*p.y(),ss*p.x()+c*p.y());std::vector<double> forward(points.size(),INF),reverse(q.size(),INF);for(size_t i=0;i<points.size();++i)for(size_t j=0;j<q.size();++j){double dist=(points[i]-q[j]).norm();forward[i]=std::min(forward[i],dist);reverse[j]=std::min(reverse[j],dist);}std::sort(forward.begin(),forward.end());std::sort(reverse.begin(),reverse.end());size_t nf=std::max(size_t(3),size_t(.8*forward.size())),nr=std::max(size_t(3),size_t(.8*reverse.size()));double total=0.;for(size_t k=0;k<nf;++k)total+=forward[k];for(size_t k=0;k<nr;++k)total+=reverse[k];double error=total/(nf+nr);if(error<best.first)best={error,entry.first};}
  return best;
 }
 // A partial face cannot supply a centre velocity. Its measured hull still
 // bounds the vehicle centre: every point must fit inside the known body.
 // Use the closest compatible centre to prevent open-loop drift between fits.
 static Point constrain_to_support(const Json::Value& object,Point prediction,
                                   const Point& tangent,double length,double width) {
  const auto& hull=object["latest_measured_hull"];
  if(!hull.isArray() || hull.size()<3)return prediction;
  Point normal(-tangent.y(),tangent.x());
  Point lo=Point::Constant(INF),hi=Point::Constant(-INF);
  for(const auto& xy:hull) {
   if(!xy.isArray() || xy.size()!=2 || !xy[0].isNumeric() || !xy[1].isNumeric())return prediction;
   Point p(xy[0].asDouble(),xy[1].asDouble());
   if(!p.allFinite())return prediction;
   Point local(p.dot(tangent),p.dot(normal));
   lo=lo.cwiseMin(local);hi=hi.cwiseMax(local);
  }
  // Same 4 cm edge tolerance as lead_body_reference. An inconsistent
  // hull constrains neither axis and remains in the collision scene.
  Point half(.5*length+.04,.5*width+.04);
  Point lower=hi-half,upper=lo+half;
  if((lower.array()>upper.array()).any())return prediction;
  return clip(prediction.dot(tangent),lower.x(),upper.x())*tangent+
         clip(prediction.dot(normal),lower.y(),upper.y())*normal;
 }
 // Reuse the last physical support of the same known moving lead only after
 // it has left the rear field of view. Keep the generic hazard in the packet
 // as the fallback when its real observation expires.
 bool annotate_rear_lead(Json::Value& o,Pose ego,double source,double beam_min,double beam_max) const {
  const double age=source-o["stamp"].asDouble();
  if(!rear_fov_prediction_enabled || !(last_straight_accepted || last_straight_geometry) || !straight_gate.allowed
     || age<0 || age>kRearLeadObservationLimit || source-stamp<0
     || source-stamp>kRearLeadObservationLimit || o["hits"].asInt()<4
     || o.get("map_supported",false).asBool() || !o.get("has_moved",false).asBool())return false;
  const auto memory=o.get("memory_state","").asString();
  // Memory has already confirmed a missed return. The rear FOV test
  // below determines when to switch without waiting for a second timer.
  if(memory!="predicted_hold" && memory!="occluded_unknown")return false;
  const Json::Value& measured=memory=="occluded_unknown"?o["retired_measurement"]:o;
  if(!measured.isObject())return false;
  const Point lo=low(measured),hi=high(measured);
  const Point velocity(measured["vx"].asDouble(),measured["vy"].asDouble());
  const double heading=a.route.front().yaw;
  const Point tangent(std::cos(heading),std::sin(heading)),normal(-tangent.y(),tangent.x());
  const Point centre=.5*(lo+hi);
  const Point sensor(o["sensor_x"].asDouble(),o["sensor_y"].asDouble());
  const Point vehicle_heading(std::cos(ego.yaw),std::sin(ego.yaw));
  const Point from_ego=centre-(ego.xy()+.27*vehicle_heading);
  const double bearing=wrap(std::atan2(from_ego.y(),from_ego.x())-ego.yaw);
  const double angular_half_extent=std::asin(std::min(1.,.5*(hi-lo).norm()/std::max(.01,from_ego.norm())));
  if(!std::isfinite(lo.sum()+hi.sum()+velocity.sum()+sensor.sum()+ego.yaw) ||
     (lo.array()>hi.array()).any() || (hi-lo).maxCoeff()>.55 ||
     velocity.dot(tangent)<0 || velocity.norm()>kRearLeadSpeedLimit ||
     std::abs(velocity.dot(normal))>.08 || from_ego.norm()<.30 ||
     std::abs(wrap(ego.yaw-heading))>.30 ||
     from_ego.dot(vehicle_heading)>-.60*from_ego.norm() ||
     !std::isfinite(beam_min+beam_max) || beam_min>0 || beam_max<0 ||
     std::abs(bearing)-angular_half_extent<=std::max(-beam_min,beam_max))return false;

  RearLeadForecast f;
  f.rear=f.right=INF;f.front=f.left=-INF;
  for(Point corner:{lo,hi,Point(lo.x(),hi.y()),Point(hi.x(),lo.y())}) {
   const double s=corner.dot(tangent),d=corner.dot(normal);
   f.rear=std::min(f.rear,s);f.front=std::max(f.front,s);
   f.right=std::min(f.right,d);f.left=std::max(f.left,d);
  }
  // The last measured support must already be behind the ego rear axle area.
  // This gate identifies rear-view loss, not clearance at the present time.
  if(ego.xy().dot(tangent)-.32<=f.front || (sensor-centre).dot(tangent)<.15 ||
     std::abs((centre-a.route.front().xy()).dot(normal)-d)>.12)return false;
  // The sensor observed the front-facing support. Complete hidden length
  // away from the sensor and bound the unobserved width on either side.
  f.rear=std::min(f.rear,f.front-length);
  const double missing_width=std::max(0.,width-(f.left-f.right));
  f.right-=missing_width;
  f.left+=missing_width;
  f.speed=velocity.dot(tangent);
  f.speed_is_observed=last_straight_accepted && std::abs(o["stamp"].asDouble()-last_motion_fit)<=.6 &&
      std::abs(f.speed-world_velocity.dot(tangent))<=kRearLeadSpeedError;
  auto& prediction=o["rear_lead_forecast"];
  prediction["rear_m"]=f.rear;prediction["front_m"]=f.front;
  prediction["right_m"]=f.right;prediction["left_m"]=f.left;
  prediction["speed_mps"]=f.speed;
  prediction["speed_is_observed"]=f.speed_is_observed;
  return true;
 }

public:
 explicit LeadIdentity(const Assets& assets,const Json::Value& config):a(assets){
  active=config.get("enabled",false).asBool();if(!active)return;
  straight_trial=config.get("motion_prior", "route_aligned").asString()=="constant_heading_straight";
  rear_fov_prediction_enabled=straight_trial && config.get("rear_fov_prediction",false).asBool();
  body_reference_enabled=straight_trial && config.get("body_reference_v2",false).asBool();
  if(config["scene_assumption"]!="only_lead_vehicle_may_move")throw std::runtime_error("lead_scene_scope_missing");
  length=config["operator_body_length_m"].asDouble();width=config["operator_body_width_m"].asDouble();
  if(length<.1||length>.8||width<.1||width>.6)throw std::runtime_error("lead_reported_dimensions");
  min_ahead=config.get("acquisition_s_ahead_min_m",.6).asDouble();max_ahead=config.get("acquisition_s_ahead_max_m",3.3).asDouble();max_d=config.get("acquisition_abs_d_max_m",.65).asDouble();shape_limit=config.get("shape_error_limit_m",.06).asDouble();
  confirmation_frames=config.get("confirmation_frames",3).asInt();
  straight_hold=config.get("straight_prediction_hold_s",.4).asDouble();
  if(confirmation_frames<2 || confirmation_frames>3 || !std::isfinite(straight_hold) || straight_hold<.4 || straight_hold>.8)
    throw std::runtime_error("lead_association_timing");
  if(min_ahead<.3||max_ahead>4.||max_ahead<=min_ahead||max_d<=0||max_d>.8||shape_limit<=0||shape_limit>.08)throw std::runtime_error("lead_acquisition_bounds");
  if(config["templates"].size()!=8)throw std::runtime_error("lead_requires_eight_templates");
  for(const auto& row:config["templates"]){std::vector<Point> points;for(const auto& p:row["centered_xy_m"]){if(p.size()!=2||!std::isfinite(p[0].asDouble()+p[1].asDouble()))throw std::runtime_error("lead_template_schema");points.emplace_back(p[0].asDouble(),p[1].asDouble());}if(points.size()<6||points.size()>128)throw std::runtime_error("lead_template_size");templates.emplace_back(row["name"].asString(),points);}
 }
 Json::Value status()const{return diagnostic;}
 Json::Value apply(Json::Value objects,const std::vector<Point>& cloud,Pose ego,double source,double beam_min=-INF,double beam_max=INF,double running_cruise=0.){
  if(!active)return objects;if(!objects.isArray()||objects.size()>128||!std::isfinite(source)||source<=last_input)throw std::runtime_error("lead_observation_time_or_capacity");last_input=source;
  const double es=project(ego.xy()).s;
  const double size_limit=std::hypot(std::min(.8,length+.22),std::min(.75,width+.18));
  const double elapsed=locked?source-stamp:0.;
  const bool bridge_gap=locked && straight_trial && aligned && last_straight_geometry &&
    straight_gate.allowed && running_cruise>0. && elapsed>.15 && elapsed<=straight_hold;
  const Point expected=locked?at(s+(bridge_gap?running_cruise:route_v)*elapsed,d):Point::Zero();
  Point support_velocity=world_velocity;
  if(bridge_gap)support_velocity=running_cruise*Point(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
  const Point expected_support=has_support?last_support+support_velocity*std::min(elapsed,.8):expected;
  std::vector<std::vector<int>> sets;
  std::vector<int> eligible;
  std::vector<bool> same_track(objects.size());
  int map_background_excluded=0;
  for(size_t k=0;k<objects.size();++k) {
   const auto& o=objects[int(k)];
   const Point lo=low(o),hi=high(o),center=.5*(lo+hi);
   const auto p=project(center);
   const double size=(hi-lo).maxCoeff();
   const Point raw(o["vx"].asDouble(),o["vy"].asDouble());
   const bool moved=o.get("has_moved",false).asBool();
   const bool quiet=o.get("fixed_world",false).asBool() ||
                    (o.get("stationary_history",false).asBool() && raw.norm()<=.08);
   if(o.get("map_supported",false).asBool() && !moved && quiet) {
    ++map_background_excluded;
    continue;
   }
   // A fitted body centre can lag a changing visible face. Current support
   // from the same memory track has a separate, short association gate.
   const bool known=locked && std::find(associated_ids.begin(),associated_ids.end(),
                                          o["id"].asInt())!=associated_ids.end();
   same_track[k]=known && elapsed<=.6 && (center-expected_support).norm()<=.22+.8*elapsed;
   const bool initial=p.s-es>=min_ahead && p.s-es<=max_ahead && std::abs(p.d)<=max_d;
   const bool reachable=(center-expected).norm()<.24+.8*std::min(elapsed,.8);
   if(locked && !known && v>.10 && quiet && !moved && raw.norm()<=.08)continue;
   const bool plausible=locked?(same_track[k] || (reachable && std::abs(p.d-d)<=.30)):initial;
   if(size<.06 || size>size_limit || !plausible || o.get("visibility_hazard",false).asBool()
      || o.get("memory_state","observed").asString()!="observed" || o["hits"].asInt()<4)continue;
   eligible.push_back(k);sets.push_back({int(k)});
  }
  const size_t pair_limit=std::min(size_t(12),eligible.size());
  for(size_t i=0;i<pair_limit;++i)for(size_t j=i+1;j<pair_limit;++j) {
   const int u=eligible[i],w=eligible[j];
   const Point lo=low(objects[u]).cwiseMin(low(objects[w])),hi=high(objects[u]).cwiseMax(high(objects[w]));
   const Point gap=(low(objects[u])-high(objects[w])).cwiseMax(low(objects[w])-high(objects[u])).cwiseMax(Point::Zero());
   if(gap.norm()<=.2 && (hi-lo).maxCoeff()<=size_limit)sets.push_back({u,w});
  }
  std::vector<Candidate> candidates;
  for(const auto& indices:sets) {
   Point lo=low(objects[indices[0]]),hi=high(objects[indices[0]]);
   bool same=false;
   for(int k:indices) {
    lo=lo.cwiseMin(low(objects[k]));hi=hi.cwiseMax(high(objects[k]));
    same|=same_track[k];
   }
   std::vector<Point> support;
   for(auto point:cloud)if((point.array()>=(lo.array()-.02)).all()&&(point.array()<=(hi.array()+.02)).all())
    support.push_back(point);
   const auto shape=match(support);
   // Keep a continuous single memory track through partial views. A newly
   // acquired or merged support still needs an actual template match.
   if(shape.first>shape_limit && !(same && indices.size()==1))continue;
   const Point center=.5*(lo+hi);
   const double error=std::min(shape.first,shape_limit);
   const double cost=error+(locked?.35*(center-(same?expected_support:expected)).norm():0.);
   candidates.push_back({indices,center,shape.first,cost,shape.first<=shape_limit?shape.second:"",same});
  }
  std::sort(candidates.begin(),candidates.end(),[](const Candidate& u,const Candidate& w){
   if(u.same_track!=w.same_track)return u.same_track;
   return u.cost<w.cost;
  });
  int selected=candidates.empty()?-1:0;
  std::string reason="no_matching_support";
  if(selected==0) {
   reason="candidate";
   for(size_t k=1;k<candidates.size();++k) {
    if(candidates[k].same_track!=candidates[0].same_track)break;
    bool shared=false;
    for(int i:candidates[0].indices)for(int j:candidates[k].indices)shared|=i==j;
    if(shared)continue;
    if(candidates[k].cost-candidates[0].cost<.025){selected=-1;reason="ambiguous_candidates";}
    break;
   }
  }
  if(selected==0 && !candidates[0].same_track) {
   const auto& c=candidates[0];
   std::vector<int> ids;
   for(int k:c.indices)ids.push_back(objects[k]["id"].asInt());
   const bool shared=std::any_of(ids.begin(),ids.end(),[&](int id){
    return std::find(pending_ids.begin(),pending_ids.end(),id)!=pending_ids.end();
   });
   const double gap=source-pending_seen;
   const double jump=(c.center-pending_center).norm();
   // A split can produce a new memory ID on consecutive frames. Only
   // count it as the same reacquisition if its support remains continuous.
   const bool continuous=shared?jump<=.18:jump<=.045+kMaximumObservedObstacleSpeedMps*gap;
   if(pending_count==0 || gap>.25 || !continuous) {
    pending_stamp=source;pending_count=0;
   }
   ++pending_count;pending_ids=ids;pending_center=c.center;pending_seen=source;
   if(pending_count<confirmation_frames || (confirmation_frames==3 && source-pending_stamp<.15)) {
    selected=-1;reason=locked?"confirming_reacquisition":"confirming_candidate";
   } else {
    pending_ids.clear();pending_count=0;
   }
  } else {
   pending_ids.clear();pending_count=0;
  }
  std::vector<bool> chosen(objects.size());
  bool straight_gate_now=false;
  diagnostic=Json::Value();diagnostic["enabled"]=true;diagnostic["identity_loss_requests_stop"]=false;diagnostic["lead_length_m"]=length;diagnostic["lead_width_m"]=width;diagnostic["map_background_excluded"]=map_background_excluded;
  if(selected==0){
   const auto& c=candidates[0];Point motion_centre=c.center;bool measure_motion=true;
   const bool continuing=c.same_track;
   if(locked && !continuing){history.clear();last_motion_fit=-INF;}
   last_body_valid=false;last_body_observed=false;
   if(body_reference_enabled) {
    Point lo=low(objects[c.indices[0]]),hi=high(objects[c.indices[0]]);
    for(int k:c.indices){lo=lo.cwiseMin(low(objects[k]));hi=hi.cwiseMax(high(objects[k]));}
    std::vector<Point> support;for(auto point:cloud)if((point.array()>=(lo.array()-.02)).all()&&(point.array()<=(hi.array()+.02)).all())support.push_back(point);
    const auto& first=objects[c.indices[0]];
    Point sensor(first["sensor_x"].asDouble(),first["sensor_y"].asDouble());
    Point prediction_velocity=world_velocity;
    if(straight_trial && straight_gate.allowed) {
      Point heading(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
      prediction_velocity=std::max(0.,world_velocity.dot(heading))*heading;
    }
    // The same straight-course assumption must govern hidden-body state as
    // forecast output. Do not integrate support-centre lateral jitter into
    // an unobserved body position; raw support and departure veto survive.
    Point predicted=locked?body_centre+prediction_velocity*std::max(0.,source-stamp):c.center;
    auto fitted=lead_body_reference(support,sensor,a.route.front().yaw,length,width,continuing,predicted);
    if(fitted.valid){motion_centre=fitted.centre;last_body_valid=true;last_body_observed=fitted.along_observed;measure_motion=fitted.along_observed;}
    else measure_motion=false;
    if(!fitted.valid && continuing)motion_centre=predicted;
    if(continuing && !measure_motion && c.indices.size()==1) {
      Point tangent(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
      motion_centre=constrain_to_support(first,motion_centre,tangent,length,width);
    }
    if(locked && continuing) {
      // The correction budget accrues only over this source interval. A
      // previously missing velocity fit does not give a new centre unlimited
      // travel when the visible face changes. Leave actual returns untouched.
      const double reach=kMaximumObservedObstacleSpeedMps*elapsed;
      const Point delta=motion_centre-body_centre;
      const double distance=delta.norm();
      if(distance>reach+1e-6) {
        motion_centre=body_centre+delta*(reach/distance);
        last_body_valid=false;last_body_observed=false;measure_motion=false;
        diagnostic["body_reference_rejection"]="position_innovation";
        diagnostic["centre_correction_limited_m"]=distance-reach;
      }
    }
   }
   auto motion_projection=project(motion_centre);
   if(measure_motion)history.push_back({source,motion_projection.s,motion_projection.d,motion_centre});
   while(history.size()>1&&source-history.front().stamp>.6)history.pop_front();
   double speed=0.,rate=0.,lateral=0.;Point observed_velocity=Point::Zero();
   if(measure_motion && history.size()>=3 && source-history.front().stamp>=.25){
    // ds/dt is not physical speed on an offset curved route. Fit measured
    // world displacement for velocity; retain station rate only for s prediction.
    double mt=0.,ms=0.,md=0.;Point mc=Point::Zero();
    for(const auto& h:history){mt+=h.stamp;mc+=h.center;ms+=h.s;md+=h.d;}
    const double count=history.size();mt/=count;mc/=count;ms/=count;md/=count;
    double den=0.,rs=0.,rd=0.;Point numerator=Point::Zero();
    for(const auto& h:history){double dt=h.stamp-mt;den+=dt*dt;numerator+=dt*(h.center-mc);rs+=dt*(h.s-ms);rd+=dt*(h.d-md);}
    if(den>1e-8){observed_velocity=numerator/den;speed=observed_velocity.dot(motion_projection.t);rate=rs/den;lateral=rd/den;last_motion_fit=source;}
   } else if(locked) {
    observed_velocity=world_velocity;speed=v;rate=route_v;lateral=vd;
   }
   if(body_reference_enabled && !measure_motion && source-last_motion_fit>.6) {
    diagnostic["velocity_source"]="bounded_raw_support_fallback";
    // A retained old history sample is not a fresh body-velocity fit.
    // Use fresh visible support motion when body fitting is unavailable;
    // do not renew last_motion_fit or manufacture a full body observation.
    Point raw=Point::Zero();
    for(int k:c.indices)raw+=Point(objects[k].get("vx",0.).asDouble(),objects[k].get("vy",0.).asDouble());
    raw/=double(c.indices.size());
    if(std::isfinite(raw.x()+raw.y()) && raw.norm()<=kMaximumObservedObstacleSpeedMps) {
      observed_velocity=raw;speed=raw.dot(motion_projection.t);rate=speed;
      lateral=raw.dot(Point(-motion_projection.t.y(),motion_projection.t.x()));
    }
   }
   aligned=std::abs(lateral)<=.15&&speed>=-.08&&speed<=kMaximumObservedObstacleSpeedMps;
   if(continuing){speed=.65*v+.35*speed;rate=.65*route_v+.35*rate;observed_velocity=.65*world_velocity+.35*observed_velocity;}
   world_velocity=observed_velocity;
   last_support=c.center;has_support=true;
   stamp=source;s=motion_projection.s;d=motion_projection.d;v=speed;route_v=rate;vd=lateral;body_centre=motion_centre;locked=true;reason="associated";
   diagnostic["body_reference_valid"]=last_body_valid;
   diagnostic["velocity_measurement_used"]=measure_motion;
   diagnostic["motion_reference"]=body_reference_enabled?"known_outer_rectangle_centre":"visible_support_centre";
   if(std::isfinite(c.error))diagnostic["shape_error_m"]=c.error;
   diagnostic["matched_template"]=c.view;
   diagnostic["association_evidence"]=continuing && c.view.empty()?"continuous_partial_support":
     (continuing?"continuous_support_and_template":"confirmed_template_acquisition");
   associated_ids.clear();
   Point heading(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
   // Persist a confirmed CV state across a short unobservable face. Window
   // trimming must not revoke a valid prior merely because fewer than 0.25 s
   // of new measurable faces remain. The established fit still expires.
   const bool recent_motion=source-last_motion_fit>=0 && source-last_motion_fit<=.6;
   Point raw_velocity=Point::Zero();
   for(int k:c.indices)raw_velocity+=Point(objects[k].get("vx",0.).asDouble(),objects[k].get("vy",0.).asDouble());
   raw_velocity/=double(c.indices.size());
   // The known straight-course prior does not require an observable thin
   // face. Keep raw motion as an independent veto; never infer a measured
   // velocity from a rejected body fit. Unfitted speed is a bounded interval.
   straight_gate_now=straight_gate.update(raw_velocity,heading,source);
   if(straight_trial && !straight_gate_now)aligned=false;
   last_straight_geometry=straight_trial && aligned && straight_gate_now;
   last_straight_accepted=straight_trial && aligned && straight_gate_now && recent_motion && world_velocity.norm()<=kMaximumObservedObstacleSpeedMps && world_velocity.dot(heading)>=-.08 && std::abs(world_velocity.dot(Point(-heading.y(),heading.x())))<=.10;
   diagnostic["motion_fit_age_s"]=std::isfinite(last_motion_fit)?Json::Value(source-last_motion_fit):Json::Value();
   diagnostic["motion_state"]=measure_motion?"measurement_update":"bounded_prediction_without_new_velocity_measurement";
   for(int k:c.indices){chosen[k]=true;associated_ids.push_back(objects[int(k)]["id"].asInt());diagnostic["component_ids"].append(objects[int(k)]["id"]);}
  }
  else if(locked) {
   if(reason!="confirming_reacquisition")reason=source-stamp<=.6?"temporarily_unobserved":"identity_unresolved";
   Point raw=Point::Zero();int count=0;
   for(const auto& o:objects)if(std::find(associated_ids.begin(),associated_ids.end(),o["id"].asInt())!=associated_ids.end() && !o.get("visibility_hazard",false).asBool() && source-o["stamp"].asDouble()>=0 && source-o["stamp"].asDouble()<=.4) {
    raw+=Point(o.get("vx",0.).asDouble(),o.get("vy",0.).asDouble());++count;
   }
   if(count)straight_gate_now=straight_gate.update(raw/double(count),Point(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw)),source);
  }
  diagnostic["straight_motion_gate"]=straight_gate.diagnostic();
  diagnostic["reason"]=reason;diagnostic["locked"]=locked;diagnostic["route_aligned"]=aligned;
  if(locked){diagnostic["s_m"]=s;diagnostic["d_m"]=d;diagnostic["speed_mps"]=v;diagnostic["route_station_rate_mps"]=route_v;diagnostic["velocity_definition"]="physical_world_displacement_projected_on_route_tangent";diagnostic["lateral_speed_mps"]=vd;diagnostic["age_s"]=source-stamp;if(aligned&&source-stamp<=.6)for(int k=0;k<=16;++k){double future=.1*k;Point p=at(s+std::max(0.,route_v)*(source-stamp+future),d);Json::Value row(Json::arrayValue);row.append(future);row.append(p.x());row.append(p.y());diagnostic["predicted_route_positions"].append(row);}}
  for(size_t k=0;k<objects.size();++k){auto& o=objects[int(k)];if(chosen[k]){o["semantic_role"]="lead_vehicle";o["lead_route_aligned"]=aligned;o["lead_body_reference_required"]=body_reference_enabled;if(aligned&&o.get("has_moved",false).asBool()&&!o.get("fixed_world",false).asBool()){auto p=project(.5*(low(o)+high(o)));o["velocity_before_route_prior"].append(o["vx"]);o["velocity_before_route_prior"].append(o["vy"]);o["vx"]=std::max(0.,v)*p.t.x();o["vy"]=std::max(0.,v)*p.t.y();}
   Point heading(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
   if(last_straight_accepted || last_straight_geometry) {
     o["lead_speed_interval_required"]=!last_straight_accepted;
     // A changing visible face shifts the measured support centre sideways.
     // Once the measured motion passes the explicit straight-trial gate,
     // predict translation along that heading, retaining the measured box.
     // The gate above still uses unprojected motion and revokes this prior
     // on a real lateral departure; no obstacle support is removed.
     Point predicted=std::max(0.,world_velocity.dot(heading))*heading;
     o["lead_motion_prior"]="constant_heading_straight";
     o["straight_prior_measured_vx"]=world_velocity.x();o["straight_prior_measured_vy"]=world_velocity.y();
     o["vx"]=predicted.x();o["vy"]=predicted.y();
   }
   if(last_body_valid && last_body_observed) {
     auto& model=o["lead_body_model"];model["valid"]=true;model["center_xy"].append(body_centre.x());model["center_xy"].append(body_centre.y());
     model["heading_rad"]=a.route.front().yaw;model["length_m"]=length;model["width_m"]=width;model["source_stamp"]=source;
   }
   continue;}
   const bool previously_associated=std::find(associated_ids.begin(),associated_ids.end(),o["id"].asInt())!=associated_ids.end();
   if(selected<0 && previously_associated && annotate_rear_lead(o,ego,source,beam_min,beam_max)){
    o["semantic_role"]="occluded_straight_lead";
    diagnostic["rear_fov_forecast_id"]=o["id"];
    continue;
   }
   Point center=.5*(low(o)+high(o));bool unresolved=(locked && previously_associated && source-stamp>=0 && (rear_fov_prediction_enabled || source-stamp<=.6))||(locked&&selected<0&&(center-at(s+std::max(0.,route_v)*std::min(source-stamp,.6),d)).norm()<.35+.8*std::min(source-stamp,.8));
   if(unresolved){
    o["semantic_role"]="unresolved_near_lead";
    const double hold=source-stamp,age=source-o["stamp"].asDouble();
    const bool same_id=std::find(associated_ids.begin(),associated_ids.end(),o["id"].asInt())!=associated_ids.end();
    // Preserve only an already associated track during a bounded sensor
    // occlusion. Never renew its source time, assign a new ID, discard its
    // support, or apply this assumption to unknown nearby objects.
    Point raw(o.get("vx",0.).asDouble(),o.get("vy",0.).asDouble());
    Point gate_t(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw)),gate_n(-gate_t.y(),gate_t.x());
    const bool raw_straight=straight_gate_now && std::isfinite(raw.sum()) && raw.norm()<=kMaximumObservedObstacleSpeedMps && raw.dot(gate_t)>=-.08 && std::abs(raw.dot(gate_n))<.25;
    if(selected<0 && (last_straight_accepted || last_straight_geometry) && raw_straight && same_id && hold>=0 && hold<=straight_hold && age>=0 && age<=straight_hold && (o.get("memory_state","").asString()=="predicted_hold" || o.get("memory_state","").asString()=="observed") && !o.get("visibility_hazard",false).asBool()) {
     Point heading(std::cos(a.route.front().yaw),std::sin(a.route.front().yaw));
     Point predicted=std::max(0.,world_velocity.dot(heading))*heading;
     o["semantic_role"]="lead_vehicle";o["lead_route_aligned"]=true;
     o["lead_motion_prior"]="constant_heading_straight";
     o["lead_speed_interval_required"]=!last_straight_accepted;
     o["lead_association_state"]="bounded_previous_id";o["lead_prior_hold_s"]=hold;
     o["lead_flank_motion_verified"]=std::abs(raw.dot(gate_n))<=.08 && raw.dot(gate_t)>=-.02;
     o["vx"]=predicted.x();o["vy"]=predicted.y();
    }
    continue;
   }
   const Point raw(o["vx"].asDouble(),o["vy"].asDouble());
   const bool moving=o.get("has_moved",false).asBool() || raw.norm()>.08;
   o["semantic_role"]=moving?"unclassified_moving_obstacle":"unclassified_obstacle";
  }
  return objects;
 }
};
} // namespace frenet
