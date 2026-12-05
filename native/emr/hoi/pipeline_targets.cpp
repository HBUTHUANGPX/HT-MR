#include "pipeline_targets.hpp"
#include "numpy_gaussian.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
double number(const umr::Value&v,const char*k){const auto*p=v.find(k);if(!p)throw std::invalid_argument(std::string("HOI target option missing: ")+k);return p->kind==umr::Value::Kind::Float?p->real:std::stod(p->text);}
int index(std::span<const std::string> names,const std::string&name){auto p=std::find(names.begin(),names.end(),name);if(p==names.end())throw std::invalid_argument("HOI target joint missing: "+name);return p-names.begin();}
}
HoiBodyTargets make_hoi_body_targets(const HumanMotion&human,const HumanObjectTargets&targets,
 const std::array<Matrix,2>&floating,const CombinedHoiRobot&robot,
 std::span<const std::string>hand_names,std::span<const std::string>body_names,
 const Vector&lo,const Vector&hi,const Mat3&torso_offset,const umr::Value&cfg,const Vector&lift,bool articulated){
 const size_t T=human.num_frames(),J=human.joint_names.size();
 if(lo.size()!=static_cast<int>(body_names.size())||hi.size()!=lo.size()||lift.size()!=static_cast<int>(T)||targets.arm_directions.size()!=T)
  throw std::invalid_argument("HOI body target dimensions");
 HoiBodyTargets out;out.raw.body=human;out.raw.params={{targets.scene.scale,targets.scene.scale,-targets.scene.offset.z()},targets.human_leg,0.,targets.ankle_height};
 out.raw.targets.resize(T);out.palm_weights.resize(T);out.blend.resize(T);out.contact_blend.resize(T);
 std::array<std::vector<int>,2> fingers;
 for(int side=0;side<2;++side){if(floating[side].rows()!=static_cast<int>(T)||floating[side].cols()!=static_cast<int>(hand_names.size()+6))throw std::invalid_argument("HOI floating target dimensions");
  for(const auto&name:hand_names){int original=index(robot.hand_joints[0],name);if(original>=static_cast<int>(robot.hand_joints[side].size()))throw std::invalid_argument("HOI mirrored finger order");int full=index(body_names,robot.hand_joints[side][original]);fingers[side].push_back(full);out.finger_columns.push_back(full);}
  const auto&p=targets.object.hands[side];if(p.target.size()!=T||p.near.size()!=T||p.smoothed.size()!=T||p.weight.size()!=static_cast<int>(T))throw std::invalid_argument("HOI palm target dimensions");
  out.near_palms[side]=p.near;out.smoothed_palms[side]=p.smoothed;
  for(size_t t=0;t<T;++t){out.raw.targets[t].palms[side]=p.target[t];out.raw.targets[t].palm_weights[side]=p.weight[t];out.palm_weights[t][side]=p.weight[t];out.blend[t][side]=p.blend[t];out.contact_blend[t][side]=p.contact_blend[t];}
 }
 std::sort(out.finger_columns.begin(),out.finger_columns.end());
 if(std::adjacent_find(out.finger_columns.begin(),out.finger_columns.end())!=out.finger_columns.end())
  throw std::invalid_argument("HOI finger columns overlap");
 for(size_t t=0;t<T;++t){auto&f=out.raw.targets[t];f.fingers=Vector::Zero(out.finger_columns.size());
  for(int side=0;side<2;++side)for(size_t j=0;j<hand_names.size();++j){int col=fingers[side][j];auto slot=std::lower_bound(out.finger_columns.begin(),out.finger_columns.end(),col)-out.finger_columns.begin();f.fingers[slot]=std::min(std::max(floating[side](t,6+j),lo[col]),hi[col]);}
 }
 Eigen::Vector2d knee_lo,knee_hi;int sd=0;for(const std::string side:{"left","right"}){int k=index(body_names,side+"_knee_joint");knee_lo[sd]=lo[k];knee_hi[sd++]=hi[k];}
 const auto smooth=hoi_smooth_targets(human,targets.scene.scale,torso_offset,knee_lo,knee_hi,number(cfg,"knee_sigma_frames"),number(cfg,"smooth_head_still_mps"),number(cfg,"smooth_head_moving_mps"));
 const double held_scale=number(cfg,"arm_dir_held_scale"),held_sigma=number(cfg,"arm_dir_held_sigma_frames");Matrix follow=Matrix::Zero(T,2);
 if(held_scale!=1){
  for(size_t t=0;t<T;++t)for(int k=0;k<2;++k)follow(t,k)=std::clamp(out.blend[t][k]-out.contact_blend[t][1-k],0.,1.)*(articulated||cfg.find("feedback")->text=="none"?0.:lift[t]);
  Matrix before=follow;for(size_t t=0;t<T;++t)for(int k=0;k<2;++k)follow(t,k)=std::max(before(t,k),(1.-out.contact_blend[t][k])*before(t,1-k));
  if(held_sigma>0)follow=follow.cwiseMin(numpy_gaussian_filter(follow,held_sigma));
 }
 const auto pelvis=human.index("pelvis");const double elbow_free=number(cfg,"smooth_elbow_free_scale");
 for(size_t t=0;t<T;++t){auto&f=out.raw.targets[t];f.arm_directions=targets.arm_directions[t];f.pelvis_xy=targets.scene.scale*human.positions[t*J+pelvis].head<2>();
  if(cfg.find("smooth_pelvis_point")->text=="hip_centre")f.hip_xy=smooth.hip_xy[t];
  if(number(cfg,"smooth_w_knee_deg")>0)f.knee_flex=smooth.knee_flex[t];
  if(number(cfg,"smooth_w_elbow_cm")>0){f.elbow_directions=smooth.elbow_directions[t];f.elbow_torso=smooth.elbow_torso[t];for(int k=0;k<2;++k)f.elbow_weights[k]=1.-(1.-elbow_free)*(1.-std::clamp(out.blend[t][1-k],0.,1.));}
  if(number(cfg,"smooth_w_head_vel")>0||number(cfg,"smooth_head_still_arm_acc")!=1){f.head_still_human=smooth.head_still_human[t];f.head_still_weight=smooth.head_still_weight[t];}
  for(int k=0;k<2;++k){double w=1.+(held_scale-1.)*follow(t,1-k);f.arm_direction_weights2[k]=w*w;}
 }
 return out;
}
}
