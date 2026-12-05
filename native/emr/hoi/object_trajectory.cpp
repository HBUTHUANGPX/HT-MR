#include "object_trajectory.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
void require(bool ok,const char*message){if(!ok)throw std::invalid_argument(message);}
Pose matmul(const Pose&a,const Pose&b){Pose out;for(int i=0;i<4;++i)for(int j=0;j<4;++j){double s=0;for(int k=0;k<4;++k)s=std::fma(a(i,k),b(k,j),s);out(i,j)=s;}return out;}
}
ObjectTrajectoryResult object_trajectory(const ObjectGeometry&geometry,const SceneMap&scene,
    const std::array<HandTrajectoryInput,2>&hands,const ObjectTrajectoryOptions&cfg,
    std::span<const Vec3> refined_delta,std::span<const Pose> feedback,std::span<const Pose> original,const ObjectFeedbackInput* computed_feedback){
  const auto&clip=geometry.clip();const size_t T=clip.object_poses.size();
  require((refined_delta.empty()||refined_delta.size()==T)&&(feedback.empty()||feedback.size()==T)&&(original.empty()||original.size()==T),"HOI trajectory override frame counts");
  require(std::isfinite(cfg.near_m)&&std::isfinite(cfg.far_m)&&cfg.far_m>=0&&std::isfinite(cfg.palm_free_scale),"HOI trajectory distance/weight configuration");
  require(std::isfinite(cfg.near_position_sigma)&&std::isfinite(cfg.near_rotation_sigma)&&std::isfinite(cfg.free_sigma),"HOI trajectory sigma configuration");
  require(std::isfinite(cfg.rest_speed)&&std::isfinite(cfg.lift_margin)&&cfg.lift_margin>=0,"HOI trajectory rest/lift configuration");
  for(const auto&p:feedback)require(p.allFinite(),"HOI nonfinite world feedback");
  require(!computed_feedback || feedback.empty(),"HOI supply either explicit or computed feedback");
  ObjectTrajectoryResult out;
  out.delta=refined_delta.empty()?place_object(clip,scene,cfg.lift_margin):Points(refined_delta.begin(),refined_delta.end());
  for(int side=0;side<2;++side){const auto&input=hands[side];auto&r=out.hands[side];
    require(input.world_palms.size()==T&&input.world_vertices.size()==T&&input.contact.size()==T,"HOI hand trajectory frame counts");
    r.smoothed=smooth_off_contact(input.world_palms,input.contact,cfg.contact_ramp,cfg.near_position_sigma,cfg.near_rotation_sigma);
    r.contact_blend=contact_blend(input.contact,cfg.contact_ramp);
    std::vector<unsigned char> selected(T);for(size_t t=0;t<T;++t)selected[t]=r.contact_blend(t)<1.;
    r.distance=geometry.hand_distance(input.world_vertices,selected,cfg.far_m);
    r.blend.resize(T);r.weight.resize(T);
    for(size_t t=0;t<T;++t){r.blend(t)=std::max(r.contact_blend(t),distance_blend(r.distance(t),cfg.near_m,cfg.far_m));r.weight(t)=cfg.palm_free_scale+(1-cfg.palm_free_scale)*r.blend(t);}
    r.near=moved(r.smoothed,out.delta);r.free=smooth_object_poses(r.smoothed,cfg.free_sigma);
    for(auto&p:r.free)p=scene.pose(p);
    r.target=r.near;std::vector<Mat3> near_r,free_r;near_r.reserve(T);free_r.reserve(T);
    for(size_t t=0;t<T;++t){const double a=r.blend(t);r.target[t].block<3,1>(0,3)=a*r.near[t].block<3,1>(0,3)+(1-a)*r.free[t].block<3,1>(0,3);near_r.push_back(r.near[t].block<3,3>(0,0));free_r.push_back(r.free[t].block<3,3>(0,0));}
    const auto rotations=blend_rotations(near_r,free_r,Vector::Ones(T)-r.blend);for(size_t t=0;t<T;++t)r.target[t].block<3,3>(0,0)=rotations[t];
  }
  if(computed_feedback){
    std::array<std::vector<Pose>,2> near;Matrix blend(T,2),contact(T,2);
    for(int s=0;s<2;++s){near[s]=out.hands[s].near;blend.col(s)=out.hands[s].blend;contact.col(s)=out.hands[s].contact_blend;}
    out.feedback=object_feedback(clip,scene,computed_feedback->mode,computed_feedback->achieved_palms,near,blend,out.delta,computed_feedback->use_contact_blend?std::optional<Matrix>(contact):std::nullopt);
    if(out.feedback)feedback=out.feedback->transforms;
  }
  out.stage1_object=moved(clip.object_poses,out.delta);for(const auto&part:clip.parts)out.stage1_parts.push_back(moved(part.poses,out.delta));
  out.object_poses=out.stage1_object;out.part_poses=out.stage1_parts;
  if(!feedback.empty())for(size_t t=0;t<T;++t){out.object_poses[t]=matmul(feedback[t],out.object_poses[t]);for(auto&part:out.part_poses)part[t]=matmul(feedback[t],part[t]);}
  ObjectClip original_clip=clip;if(!original.empty())original_clip.object_poses.assign(original.begin(),original.end());
  out.hold=rest_hold(original_clip,out.object_poses,cfg.rest_speed);
  if(out.hold){
    out.object_poses=moved(out.object_poses,out.hold->offsets);
    for(auto&part:out.part_poses)part=moved(part,out.hold->offsets);
    // Original _stage4 aliases stage1_parts to part_poses. E @ part_poses
    // breaks that alias; without E, its in-place hold also changes stage1_parts.
    if(feedback.empty())out.stage1_parts=out.part_poses;
  }
  return out;
}
}
