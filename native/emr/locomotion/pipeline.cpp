#include "pipeline.hpp"
#include "activity.hpp"
#include <map>
namespace htmr::emr {
TrajectoryResult retarget_human(const HumanMotion&m,const RobotKinematics&r,const umr::Value&cfg,const umr::Value&robot,const ResolvedEngineGeometry&geometry){
 auto settings=configure_engine(r,cfg,robot,m.fps,geometry);auto options=configure_human_frames(m,r,cfg,robot,settings);auto frames=frames_from_human(m,options);
 return retarget_prepared(frames,r,settings,options.prepared.root,cfg);
}
TrajectoryResult retarget_prepared(const std::vector<EngineFrame>&frames,const RobotKinematics&r,const EngineSettings&settings,int root_index,const umr::Value&cfg){
 if(frames.empty())throw std::invalid_argument("first frame required");
 Eigen::VectorXd initial=Eigen::VectorXd::Zero(r.nq());const auto&root=frames.front().targets.at(root_index);initial.head(3)=root.position;initial.segment(3,4)=frax_matrix_quaternion(root.rotation);
 Activity activity;
 if(settings.trajectory.smooth.local_weight>0&&!settings.capsule_pairs.empty()){
  std::map<std::string,const RobotJoint*>parent;for(auto&j:r.joints())parent[j.child]=&j;
  Eigen::MatrixXd mask=Eigen::MatrixXd::Zero(settings.capsule_pairs.size(),r.nv());for(std::size_t p=0;p<settings.capsule_pairs.size();++p)for(int c:{settings.capsule_pairs[p].a,settings.capsule_pairs[p].b}){auto link=settings.capsules[c].link;while(parent.contains(link)){const auto*j=parent.at(link);if(j->actuator>=0)mask(p,6+j->actuator)=1.;link=j->parent;}}
  const auto&so=*cfg.find("solver");auto number=[](const umr::Value&v){return v.kind==umr::Value::Kind::Float?v.real:std::stod(v.text);};double near=number(*so.find("sca_smooth_near")),decay=number(*so.find("sca_smooth_decay"));
  activity=[&,mask,near,decay](const Eigen::VectorXd&q,const Eigen::VectorXd&previous){
   auto rows=capsule_rows(r,r.forward(q),settings.capsules,settings.capsule_pairs,-1,1.,1.);
   // Whole Offline activity fuses all closest-point coordinates and the norm.
   // With no selection and unit gain, rows.h preserves that compiler context;
   // clearance retains the separate distance-ranking context used by legacy.
   const auto& clearance=settings.profile==EngineProfile::WholeOfflineLinuxX64
       ? rows.rows.h : rows.clearance;
   return local_collision_activity(clearance,mask,previous,near,decay);
  };
 }
 return retarget_target_frames(r,initial,frames,settings,activity);
}
}
