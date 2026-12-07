#include "emr/profiling.hpp"
#include "sanity.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace htmr::emr {
namespace {
using V=umr::Value;
const V&field(const V&v,const char*name){auto*p=v.find(name);if(!p)throw std::invalid_argument(std::string("missing sanity config field: ")+name);return *p;}
double number(const V&v){return v.kind==V::Kind::Float?v.real:std::stod(v.text);}
double minimum(double a,double b){return std::isnan(a)||std::isnan(b)?std::numeric_limits<double>::quiet_NaN():std::min(a,b);}
double runtime_point_z(const RobotKinematics&r,const RobotPose&pose,const std::string&link,const Eigen::Vector3d&local){
 // Original sanity batches 1024 frames: these homogeneous four-coordinate
 // dots dispatch to the AVX Eigen runtime (unfused), unlike point-floor rows.
 const auto tf=r.frame(pose,link);double z=0.;for(int k=0;k<3;++k)z+=tf(2,k)*local[k];return z+tf(2,3);
}
double percentile(std::vector<double> values,double q){
 if(std::any_of(values.begin(),values.end(),[](double x){return std::isnan(x);}))return std::numeric_limits<double>::quiet_NaN();
 std::sort(values.begin(),values.end());double index=(values.size()-1)*q;size_t lo=static_cast<size_t>(index),hi=std::min(lo+1,values.size()-1);double f=index-lo,diff=values[hi]-values[lo];return f<.5?values[lo]+diff*f:values[hi]-diff*(1.-f);
}
}
umr::Value trajectory_sanity(const LocomotionRunner&runner,const Eigen::MatrixXd&q,double floor_tolerance){HTMR_PROFILE_SCOPE("sanity");
 if(q.rows()==0||q.cols()!=runner.robot().nq())throw std::invalid_argument("sanity needs a nonempty robot trajectory");
 if(!std::isfinite(floor_tolerance)||floor_tolerance<0)throw std::invalid_argument("invalid floor tolerance");
 const auto&r=runner.robot();const auto&g=runner.geometry();const auto&config=runner.config();auto settings=runner.settings(30.);
 auto out=V::object();auto put=[&](const char*key,double value){out.set(key,V::floating(value));};size_t nonfinite=0;double robot_violation=0.,config_violation=0.;
 const auto lower=r.lower_limits(),upper=r.upper_limits();std::vector<double> root,feet;root.reserve(q.rows());feet.reserve(q.rows());
 for(int t=0;t<q.rows();++t){root.push_back(q(t,2));for(int j=0;j<q.cols();++j)nonfinite+=!std::isfinite(q(t,j));for(int j=0;j<lower.size();++j){robot_violation=std::max({robot_violation,lower[j]-q(t,j+7),q(t,j+7)-upper[j]});config_violation=std::max({config_violation,settings.lower[j]-q(t,j+7),q(t,j+7)-settings.upper[j]});}}
 put("frames",q.rows());put("nonfinite",nonfinite);put("limit_violation_robot",robot_violation);put("limit_violation_config",config_violation);
 put("root_z_min",percentile(root,0));put("root_z_median",percentile(root,.5));put("root_z_max",percentile(root,1));
 const auto&collision=field(config,"self_collision");const bool use_caps=runner.options().self_collision&&!g.capsule_pairs.empty();
 SphereCollisionGeometry spheres;std::vector<double> sphere_shift;
 if(!use_caps){
  auto sphere_config=config;auto&sc=*sphere_config.find("self_collision");sc.set("selection",V::string("spheres"));sc.set("zero_pose_clearance",V::logical(false));
  if(!runner.options().self_collision)sc.set("extra_pairs",V::array());
  spheres=resolve_geometry_assets(r,sphere_config,runner.robot_config(),runner.options().config_root).sphere_collision;
  sphere_shift.resize(spheres.pairs.size(),0.);
  if(runner.options().self_collision&&field(collision,"selection").text=="links"&&field(collision,"zero_pose_clearance").truth())for(size_t i=0;i<sphere_shift.size();++i)sphere_shift[i]=std::min(g.sphere_collision.pairs.at(i).margin,0.);
  for(auto&pair:spheres.pairs)pair.margin=0.;
 }
 const bool zero_clearance=field(collision,"zero_pose_clearance").truth();
 std::vector<std::pair<std::string,Eigen::Vector3d>> foot_points;
 for(auto name:{"left_foot","right_foot"}){const auto&ee=field(field(runner.robot_config(),"end_effectors"),name);const auto&parent=field(field(runner.robot_config(),"joint_to_child"),field(ee,"parent_joint").text.c_str());const auto&offset=field(ee,"offset").items;foot_points.emplace_back(parent.text,Eigen::Vector3d(number(offset.at(0)),number(offset.at(1)),number(offset.at(2))));}
 double bottom_min=std::numeric_limits<double>::infinity(),self_min=bottom_min;size_t below=0,colliding=0;
 const bool have_floor=!g.floor_spheres.empty()||!g.floor_points.empty()||!g.body_points.empty();
 for(int t=0;t<q.rows();++t){
  auto pose=r.forward_sanity(q.row(t).transpose());double foot=std::numeric_limits<double>::infinity();
  for(const auto&[link,local]:foot_points)foot=minimum(foot,runtime_point_z(r,pose,link,local));feet.push_back(foot);
  if(have_floor){double bottom=std::numeric_limits<double>::infinity();for(const auto&s:g.floor_spheres)bottom=minimum(bottom,runtime_point_z(r,pose,s.link,s.center)-s.radius);for(const auto*set:{&g.floor_points,&g.body_points})for(const auto&link:*set)for(const auto&point:link.points)bottom=minimum(bottom,r.point_position(pose,link.link,point).z());bottom_min=minimum(bottom_min,bottom);below+=bottom< -floor_tolerance;}
  double distance=std::numeric_limits<double>::infinity();
  if(use_caps){auto clearance=capsule_clearances(r,pose,g.capsules,g.capsule_pairs);for(size_t i=0;i<g.capsule_pairs.size();++i){const auto&p=g.capsule_pairs[i];const double ra=g.capsules[p.a].radius,rb=g.capsules[p.b].radius;double shift=((ra+rb+p.margin)-ra)-rb;if(zero_clearance)shift-=std::min(shift,0.);distance=minimum(distance,clearance[i]+shift);}}
  else if(!spheres.pairs.empty()){auto distances=sphere_collision_distances(r,pose,spheres);for(int i=0;i<distances.size();++i)distance=minimum(distance,distances[i]-sphere_shift[i]);}
  self_min=minimum(self_min,distance);colliding+=distance< -1e-9;
 }
 put("foot_ee_z_min",percentile(feet,0));put("foot_ee_z_p5",percentile(feet,.05));put("foot_ee_z_median",percentile(feet,.5));
 if(have_floor){put("sphere_bottom_min",bottom_min);put("frames_below_floor",static_cast<double>(below)/q.rows());}
 if(use_caps||!spheres.pairs.empty()){put("self_collision_min_dist",self_min);put("frames_self_collision",static_cast<double>(colliding)/q.rows());}
 return out;
}
}
