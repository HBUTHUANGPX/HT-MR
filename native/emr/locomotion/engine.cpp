#include "engine.hpp"
#include "emr/profiling.hpp"
#include <stdexcept>
namespace htmr::emr {
namespace {
ConstraintRows combine(const std::vector<ConstraintRows>& blocks,int nv){
 Eigen::Index n=0;for(const auto&b:blocks)n+=b.G.rows();
 ConstraintRows out{Eigen::MatrixXd(n,nv),Eigen::VectorXd(n),Eigen::VectorXd(n)};Eigen::Index row=0;
 for(const auto&b:blocks){out.G.middleRows(row,b.G.rows())=b.G;out.h.segment(row,b.h.size())=b.h;out.penalty.segment(row,b.penalty.size())=b.penalty;row+=b.G.rows();}return out;
}
TaskRows combine(const std::vector<TaskRows>&blocks,int nv){
 Eigen::Index n=0;for(const auto&b:blocks)n+=b.J.rows();
 TaskRows out{Eigen::MatrixXd(n,nv),Eigen::VectorXd(n),Eigen::VectorXd(n)};Eigen::Index row=0;
 for(const auto&b:blocks){out.J.middleRows(row,b.J.rows())=b.J;out.desired.segment(row,b.desired.size())=b.desired;out.weight.segment(row,b.weight.size())=b.weight;row+=b.J.rows();}return out;
}
}
Linearization linearize_frame(const RobotKinematics&r,const Eigen::VectorXd&q,const EngineFrame&f,const EngineSettings&s,const std::optional<Eigen::Vector4d>&fk_quaternion){
 HTMR_PROFILE_SCOPE("linearize");
 if(f.targets.size()!=s.tracks.size())throw std::invalid_argument("target count differs from tracked frames");
 const auto pose=fk_quaternion?r.forward_with_root_quaternion(q,*fk_quaternion):r.forward(q);thread_local std::vector<TrackedFrame> tracked;tracked.clear();tracked.reserve(s.tracks.size());
 for(std::size_t i=0;i<s.tracks.size();++i){auto tf=r.frame(pose,s.tracks[i].link_id>=0?s.tracks[i].link_id:r.link_id(s.tracks[i].link));auto J=r.jacobian(pose,s.tracks[i].link_id>=0?s.tracks[i].link_id:r.link_id(s.tracks[i].link));TrackedFrame t;t.position=tf.topRightCorner<3,1>();t.rotation=tf.topLeftCorner<3,3>();t.target=f.targets[i].position;t.target_rotation=f.targets[i].rotation;t.Jv=J.topRows(3);t.Jw=J.bottomRows(3);t.gain_position=t.gain_rotation=s.gain;t.weight_position=s.tracks[i].position_weight;t.weight_rotation=s.tracks[i].rotation_weight;tracked.push_back(std::move(t));}
 std::vector<TaskRows> task_blocks;task_blocks.reserve(2);task_blocks.push_back(frame_task(tracked));
 if(!s.feet.empty()){thread_local std::vector<FootPoint> points;points.clear();points.reserve(s.feet.size());for(const auto&p:s.feet){Eigen::Vector3d world=r.point_position(pose,p.link_id>=0?p.link_id:r.link_id(p.link),p.point);points.push_back({world.z(),p.foot,r.jacobian(pose,p.link_id>=0?p.link_id:r.link_id(p.link),p.point).topRows(3)});}Eigen::VectorXd contact=f.contact;if(!contact.size()){int count=0;for(const auto&p:points)count=std::max(count,p.foot+1);contact=Eigen::VectorXd::Zero(count);}task_blocks.push_back(no_slip(points,contact,s.no_slip));}
 Eigen::VectorXd vmax=s.velocity/static_cast<double>(s.trajectory.steps);
 std::vector<ConstraintRows> blocks;blocks.reserve(7);blocks.push_back(joint_limits(q.tail(q.size()-7),s.lower,s.upper,-vmax,vmax,6,s.limit_gain));
 if(!s.floor_spheres.empty())blocks.push_back(sphere_floor(r,pose,s.floor_spheres,s.sphere_rows,s.floor_gain,s.floor_penalty,s.floor_margin));
 if(!s.floor_points.empty()){if(s.expanded_floor_points.empty()){std::vector<FloorSphere> points;for(const auto&link:s.floor_points)for(const auto&p:link.points)points.push_back({link.link,p,0.,link.link_id});blocks.push_back(sphere_floor(r,pose,points,s.point_rows,s.floor_gain,s.floor_penalty,s.floor_margin));}else blocks.push_back(sphere_floor(r,pose,s.expanded_floor_points,s.point_rows,s.floor_gain,s.floor_penalty,s.floor_margin));}
 if(!s.body_points.empty())blocks.push_back(link_point_floor(r,pose,s.body_points,s.body_rows,s.floor_gain,s.floor_penalty,s.floor_margin).rows);
 if(!s.capsule_pairs.empty())blocks.push_back(capsule_rows(r,pose,s.capsules,s.capsule_pairs,s.collision_rows,s.collision_gain,s.collision_penalty,s.capsule_normal_context).rows);
 if(!s.sphere_collision.pairs.empty()){
  auto add_spheres=[&](const RobotPose&collision_pose){blocks.push_back(sphere_collision_rows(r,collision_pose,s.sphere_collision,s.collision_links,s.collision_rows,s.collision_gain,s.collision_penalty,s.collision_pairs_per_link,s.collision_multi_links).rows);};
  if(s.sphere_collision.context==SphereCollisionContext::EagerLinux)add_spheres(sphere_collision_eager_pose(r,q));
  else add_spheres(pose);
 }
 auto tasks=combine(task_blocks,r.nv());auto constraints=combine(blocks,r.nv());
 if(s.fast)return assemble_fast(tasks,s.regularization,0.,constraints.G,constraints.h,constraints.penalty,Eigen::MatrixXd(0,r.nv()),Eigen::VectorXd(0));
 return assemble(tasks,s.regularization,0.,constraints.G,constraints.h,constraints.penalty,Eigen::MatrixXd(0,r.nv()),Eigen::VectorXd(0),s.violation_cost_context);
}
Linearization linearize_frame(const RobotKinematics&r,const Eigen::VectorXd&q,const EngineFrame&f,const EngineSettings&s){
 return linearize_frame(r,q,f,s,std::nullopt);
}
TrajectoryResult retarget_target_frames(const RobotKinematics&r,const Eigen::VectorXd&initial,const std::vector<EngineFrame>&frames,const EngineSettings&settings,const Activity&activity){
 if(frames.empty())throw std::invalid_argument("first frame required");
 auto s=settings;
 if(s.expanded_floor_points.empty())for(const auto&link:s.floor_points)for(const auto&p:link.points)s.expanded_floor_points.push_back({link.link,p,0.,r.link_id(link.link)});
 const bool whole_offline=s.profile==EngineProfile::WholeOfflineLinuxX64;
#if !defined(__linux__) || !defined(__x86_64__) || !defined(HTMR_EMR_XLA_AVX_GEMM)
 if(whole_offline)throw std::invalid_argument("WholeOfflineLinuxX64 profile is unavailable on this build");
#endif
 if(whole_offline){
  if(r.nv()!=35||s.trajectory.dt!=1./30.||(s.trajectory.steps!=2&&!(s.fast&&s.trajectory.steps==1))||s.capsule_pairs.size()<=32||s.collision_rows!=32)
   throw std::invalid_argument("WholeOfflineLinuxX64 requires the validated 32-row capsule configuration");
  s.capsule_normal_context=CapsuleNormalContext::WholeOfflineSelected32;
  s.violation_cost_context=ViolationCostContext::WholeOffline372;
 }
 const auto first=linearize_frame(r,initial,frames.front(),s);
 if(whole_offline&&first.qp.G.rows()!=372)
  throw std::invalid_argument("WholeOfflineLinuxX64 requires the validated 372-row QP");
 State state{initial,{Eigen::VectorXd::Zero(r.nv()),Eigen::VectorXd::Zero(first.qp.A.rows()),Eigen::VectorXd::Zero(first.qp.G.rows())}};
 // The original whole-loop graph stores normalized q but immediately evaluates
 // FK from raw/(norm(raw)*norm(normalized)). Carry that consumer value only
 // across integrations within a frame; a new scan frame reads materialized q.
 std::optional<Eigen::Vector4d> fk_quaternion;
 Integrate convergence_integrate=[&](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt){
  if(!whole_offline)return integrate_quaternion_base(q,v,dt);
  auto result=integrate_quaternion_base_context(q,v,dt);fk_quaternion=result.fk_quaternion;return result.q;
 };
 Integrate scan_integrate=[&](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt){
  if(!whole_offline)return integrate_quaternion_base(q,v,dt);
  auto result=integrate_quaternion_base_scan_context(q,v,dt);fk_quaternion=result.fk_quaternion;return result.q;
 };
 std::vector<FrameProgram> programs;programs.reserve(frames.size());
 for(std::size_t i=0;i<frames.size();++i)programs.push_back({[&,i](const Eigen::VectorXd&q){return whole_offline?linearize_frame(r,q,frames[i],s,fk_quaternion):linearize_frame(r,q,frames[i],s);},frames[i].root_velocity,[&]{fk_quaternion.reset();}});
 auto options=s.trajectory;
 options.qp.fast=s.fast;
 if(options.smooth.accel_weight.size()==0)options.smooth.accel_weight=Eigen::VectorXd::Zero(r.nv());
 double max_gain=std::max(s.gain,s.limit_gain);
 if(!s.floor_spheres.empty()||!s.floor_points.empty()||!s.body_points.empty())max_gain=std::max(max_gain,s.floor_gain);
 if(!s.capsule_pairs.empty()||!s.sphere_collision.pairs.empty())max_gain=std::max(max_gain,s.collision_gain);
 if(!s.feet.empty()&&s.no_slip.plant_weight>0)max_gain=std::max(max_gain,s.no_slip.plant_gain);
 options.converge_dt=1./max_gain;
 return retarget_programs(programs,state,convergence_integrate,scan_integrate,options,activity);
}
}
