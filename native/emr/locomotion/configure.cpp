#include "configure.hpp"
#include <map>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V=umr::Value;
const V& get(const V&v,const char*k){const auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("missing normalized config key: ")+k);return *p;}
double number(const V&v){if(v.kind==V::Kind::Float)return v.real;if(v.kind==V::Kind::Bool)return v.boolean?1.:0.;return std::stod(v.text);}
double n(const V&v,const char*k){return number(get(v,k));}
int rows(const V&v){return v.kind==V::Kind::Null?-1:static_cast<int>(number(v));}
double fallback(const V&v,double def){return v.kind==V::Kind::Null?def:number(v);}
}
EngineSettings configure_engine(const RobotKinematics&r,const V&cfg,const V&robot,double fps,const ResolvedEngineGeometry&geometry,std::optional<bool> floor_enabled,bool collision_enabled){
 if(!(fps>0))throw std::invalid_argument("positive fps required");
 const auto&mapping=get(robot,"joint_to_child");
 std::map<std::string,int> index;int next=0;for(auto&[name,child]:mapping.entries)index[name]=next++;
 if(next!=r.nv()-6)throw std::invalid_argument("robot joint map count differs from kinematics");
 for(const auto&joint:r.joints())if(joint.actuator>=0){auto it=index.find(joint.name);if(it==index.end()||it->second!=joint.actuator)throw std::invalid_argument("robot joint map order differs from kinematics");}
 EngineSettings s;s.gain=n(cfg,"gain");s.limit_gain=n(cfg,"joint_limit_gain");
 for(const auto&frame:get(cfg,"frames").items){auto link=get(frame,"robot").text;if(get(frame,"position").text=="root"&&link!=get(robot,"root_link").text)throw std::invalid_argument("root tracking frame differs from robot root");s.tracks.push_back({link,n(frame,"pos_weight"),n(frame,"rot_weight")});}
 s.lower=r.lower_limits();s.upper=r.upper_limits();s.velocity=r.velocity_limits();
 for(auto&[name,lim]:get(cfg,"joint_limit_overrides").entries){int i=index.at(name);s.lower[i]=number(lim.items.at(0));s.upper[i]=number(lim.items.at(1));}
 for(auto&[name,v]:get(cfg,"joint_velocity_overrides").entries)s.velocity[index.at(name)]=number(v);
 s.regularization=Eigen::VectorXd::Constant(r.nv(),n(cfg,"damping"));
 for(auto&[name,group]:get(cfg,"damping_groups").entries)for(const auto&joint:group.items.at(0).items)s.regularization[6+index.at(joint.text)]=number(group.items.at(1));
 const auto&solver=get(cfg,"solver");s.trajectory.steps=static_cast<int>(n(solver,"steps_per_frame"));s.trajectory.dt=1./fps;s.trajectory.converge_max_iters=static_cast<int>(n(solver,"converge_max_iters"));s.trajectory.converge_tol=n(solver,"converge_tol");s.trajectory.qp.eps_abs=n(solver,"solver_tol");s.trajectory.smooth.accel_weight=Eigen::VectorXd::Zero(r.nv());s.trajectory.smooth.accel_weight.head(3).setConstant(n(solver,"root_smooth_weight"));
 const auto&floor=get(cfg,"floor");s.floor_gain=n(floor,"gain");s.floor_margin=n(floor,"margin");s.sphere_rows=rows(get(floor,"max_rows"));s.point_rows=rows(get(floor,"point_max_rows"));s.body_rows=static_cast<int>(n(floor,"body_rows_per_link"));
 if(floor_enabled.value_or(get(floor,"constraint").truth())){if(!geometry.floor_resolved)throw std::invalid_argument("floor geometry is not resolved; sphere/point replacement cannot be skipped");s.floor_spheres=geometry.floor_spheres;s.floor_points=geometry.floor_points;s.body_points=geometry.body_points;if(s.floor_spheres.empty()&&s.floor_points.empty()&&s.body_points.empty())throw std::invalid_argument("floor constraint needs collision geometry");}
 const auto&collision=get(cfg,"self_collision");s.collision_gain=n(collision,"gain");s.collision_rows=rows(get(collision,"max_rows"));s.collision_penalty=fallback(get(collision,"penalty"),1e6);
 if(collision_enabled){if(get(collision,"selection").text!="capsules")throw std::invalid_argument("native engine alternate sphere/link collision integration is incomplete");if(!geometry.collision_resolved||geometry.capsule_pairs.empty())throw std::invalid_argument("capsule pairs and original zero-pose margins must be resolved");s.capsules=geometry.capsules;s.capsule_pairs=geometry.capsule_pairs;s.trajectory.smooth.local_weight=n(solver,"sca_smooth_weight");}
 const auto&contact=get(cfg,"contact_lock");const bool no_slip=get(contact,"enabled").truth()&&(n(contact,"no_slip_weight")>0||n(contact,"plant_weight")>0);
 if(no_slip){if(!geometry.feet_resolved)throw std::invalid_argument("foot geometry resolution required before no-slip task decision");s.feet=geometry.feet;s.no_slip.weight=n(contact,"no_slip_weight");s.no_slip.sigma=n(contact,"no_slip_sigma");s.no_slip.plant_weight=n(contact,"plant_weight");s.no_slip.plant_gain=fallback(get(contact,"plant_gain"),s.gain);s.no_slip.plant_margin=fallback(get(contact,"plant_margin"),s.floor_margin);const auto&sigma=get(contact,"plant_sigma");if(sigma.kind!=V::Kind::Null)s.no_slip.plant_sigma=number(sigma);if(!s.feet.empty()){int count=0;for(const auto&foot:s.feet)count=std::max(count,foot.foot+1);if(count!=static_cast<int>(get(contact,"ankles").items.size()))throw std::invalid_argument("no-slip feet differ from contact ankles");}}
 return s;
}
}
