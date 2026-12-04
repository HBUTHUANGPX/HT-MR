#include "engine.hpp"
#include <stdexcept>
namespace htmr::emr {
namespace {
void append(ConstraintRows& a,const ConstraintRows& b){auto n=a.G.rows();a.G.conservativeResize(n+b.G.rows(),Eigen::NoChange);a.h.conservativeResize(n+b.h.size());a.penalty.conservativeResize(n+b.penalty.size());a.G.bottomRows(b.G.rows())=b.G;a.h.tail(b.h.size())=b.h;a.penalty.tail(b.penalty.size())=b.penalty;}
void append(TaskRows&a,const TaskRows&b){auto n=a.J.rows();a.J.conservativeResize(n+b.J.rows(),Eigen::NoChange);a.desired.conservativeResize(n+b.desired.size());a.weight.conservativeResize(n+b.weight.size());a.J.bottomRows(b.J.rows())=b.J;a.desired.tail(b.desired.size())=b.desired;a.weight.tail(b.weight.size())=b.weight;}
}
Linearization linearize_frame(const RobotKinematics&r,const Eigen::VectorXd&q,const EngineFrame&f,const EngineSettings&s){
 if(f.targets.size()!=s.tracks.size())throw std::invalid_argument("target count differs from tracked frames");
 const auto pose=r.forward(q);std::vector<TrackedFrame> tracked;
 for(std::size_t i=0;i<s.tracks.size();++i){auto tf=r.frame(pose,s.tracks[i].link);auto J=r.jacobian(pose,s.tracks[i].link);TrackedFrame t;t.position=tf.topRightCorner<3,1>();t.rotation=tf.topLeftCorner<3,3>();t.target=f.targets[i].position;t.target_rotation=f.targets[i].rotation;t.Jv=J.topRows(3);t.Jw=J.bottomRows(3);t.gain_position=t.gain_rotation=s.gain;t.weight_position=s.tracks[i].position_weight;t.weight_rotation=s.tracks[i].rotation_weight;tracked.push_back(std::move(t));}
 auto tasks=frame_task(tracked);
 if(!s.feet.empty()){std::vector<FootPoint> points;for(const auto&p:s.feet){auto tf=r.frame(pose,p.link);Eigen::Vector3d world=tf.topRightCorner<3,1>()+tf.topLeftCorner<3,3>()*p.point;points.push_back({world.z(),p.foot,r.jacobian(pose,p.link,p.point).topRows(3)});}Eigen::VectorXd contact=f.contact;if(!contact.size()){int count=0;for(const auto&p:points)count=std::max(count,p.foot+1);contact=Eigen::VectorXd::Zero(count);}append(tasks,no_slip(points,contact,s.no_slip));}
 Eigen::VectorXd vmax=s.velocity/static_cast<double>(s.trajectory.steps);
 auto constraints=joint_limits(q.tail(q.size()-7),s.lower,s.upper,-vmax,vmax,6,s.limit_gain);
 if(!s.floor_spheres.empty())append(constraints,sphere_floor(r,pose,s.floor_spheres,s.sphere_rows,s.floor_gain,s.floor_penalty,s.floor_margin));
 if(!s.floor_points.empty()){std::vector<FloorSphere> points;for(const auto&link:s.floor_points)for(const auto&p:link.points)points.push_back({link.link,p,0.});append(constraints,sphere_floor(r,pose,points,s.point_rows,s.floor_gain,s.floor_penalty,s.floor_margin));}
 if(!s.body_points.empty())append(constraints,link_point_floor(r,pose,s.body_points,s.body_rows,s.floor_gain,s.floor_penalty,s.floor_margin).rows);
 if(!s.capsule_pairs.empty())append(constraints,capsule_rows(r,pose,s.capsules,s.capsule_pairs,s.collision_rows,s.collision_gain,s.collision_penalty).rows);
 return assemble(tasks,s.regularization,0.,constraints.G,constraints.h,constraints.penalty,Eigen::MatrixXd(0,r.nv()),Eigen::VectorXd(0));
}
TrajectoryResult retarget_target_frames(const RobotKinematics&r,const Eigen::VectorXd&initial,const std::vector<EngineFrame>&frames,const EngineSettings&s,const Activity&activity){
 if(frames.empty())throw std::invalid_argument("first frame required");
 auto first=linearize_frame(r,initial,frames.front(),s);
 State state{initial,{Eigen::VectorXd::Zero(r.nv()),Eigen::VectorXd::Zero(first.qp.A.rows()),Eigen::VectorXd::Zero(first.qp.G.rows())}};
 std::vector<FrameProgram> programs;programs.reserve(frames.size());
 for(std::size_t i=0;i<frames.size();++i)programs.push_back({[&,i](const Eigen::VectorXd&q){return linearize_frame(r,q,frames[i],s);},frames[i].root_velocity});
 auto options=s.trajectory;
 if(options.smooth.accel_weight.size()==0)options.smooth.accel_weight=Eigen::VectorXd::Zero(r.nv());
 double max_gain=std::max(s.gain,s.limit_gain);
 if(!s.floor_spheres.empty()||!s.floor_points.empty()||!s.body_points.empty())max_gain=std::max(max_gain,s.floor_gain);
 if(!s.capsule_pairs.empty())max_gain=std::max(max_gain,s.collision_gain);
 if(!s.feet.empty()&&s.no_slip.plant_weight>0)max_gain=std::max(max_gain,s.no_slip.plant_gain);
 options.converge_dt=1./max_gain;
 return retarget_programs(programs,state,integrate_quaternion_base,options,activity);
}
}
