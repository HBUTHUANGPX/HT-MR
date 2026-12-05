#include "hand_pipeline.hpp"
#include "hand_mirror.hpp"
#include "object_parts.hpp"
#ifdef HTMR_HAND_SURFACE
#include "surface_preparation.hpp"
#include "cavity_object_parts.hpp"
#endif
#include <chrono>
#include <stdexcept>
namespace htmr::emr {
namespace {
using Clock=std::chrono::steady_clock;
double elapsed(Clock::time_point start){return std::chrono::duration<double>(Clock::now()-start).count();}
}
HandPipelineResult run_hand_keypoint_prior(const HandRobotSpec&spec,
 const NativeHumanHandInput&input,const HandContactSourceInput&source,const HandPipelineOptions&options){
 auto settings=options.interaction;
 // Original run_clip solves the prior against seen(plugged(first surface
 // method)); the standalone keypoints preset must not select its cavity.
 settings.cavity_plug_mm=options.surface.cavity_plug_mm;
 return run_hand_keypoints(spec,input,source,settings,options.contact,options.object_max_planes);
}
HandPipelineResult run_hand_pipeline(const HandRobotSpec& spec,
 const NativeHumanHandInput& input,const HandContactSourceInput& source,const HandThumbMap& thumb,
 const HandPipelineOptions& options,const std::vector<DexterousHandFrame>& objects,
 const dexterous::MovingFrame* filter_frame,const dexterous::ContactMask* filter_contact,
 const HandPipelineResult* resume,const std::vector<bool>* window,const HandWindowOptions& window_options,
 const HandCapsuleTrajectory* other_hand,const Eigen::MatrixXd* warm_prior){
 auto start=Clock::now();
 if(options.init_source!="geometric"&&options.init_source!="keypoints")
  throw std::invalid_argument("hand pipeline: unsupported initializer source");
#ifndef HTMR_HAND_SURFACE
 if(options.surface_iterations>0||options.surface.anchor_max_depth_mm>=0)
  throw std::invalid_argument("hand pipeline: this build lacks native surface support");
#endif
 auto human=prepare_human_hand(input.motion,input.surface,input.mapping,spec.side);
 if(human.frames.empty())throw std::invalid_argument("hand pipeline: empty human motion");
 auto weights=source.weights;
 if(!source.anchors&&!source.bodies.empty()){
  if(source.kind!=HandContactKind::Proximity||weights.size())
   throw std::invalid_argument("hand pipeline: proximity bodies require proximity kind and no precomputed weights");
  weights=hand_proximity_contact(human.surface.vertices,source.bodies,source.threshold,source.ray_retry_seed).weights;
 }
 HandPipelineResult out;
 std::optional<HandPipelineResult> prior;
 if(warm_prior){
  if(options.init_source!="keypoints")throw std::invalid_argument("hand warm prior requires keypoints initializer");
  prior.emplace();prior->q=*warm_prior;
 }else if(options.init_source=="keypoints")prior=run_hand_keypoint_prior(spec,input,source,options);
 out.anchors=source.anchors?*source.anchors:hand_anchors_from_weights(human,weights,source.kind,options.contact);
 auto solver_anchors=out.anchors;
#ifdef HTMR_HAND_SURFACE
 auto surface_settings=options.surface;surface_settings.surface_iters=options.surface_iterations;
 surface_settings.articulated=options.articulated_object;
 auto surface=prepare_hand_surface(human,out.anchors,source.bodies,surface_settings,options.surface_grid);
 solver_anchors=surface.anchors;
#endif
 HandObjectPartsOptions part_options;part_options.max_planes=options.object_max_planes;
 auto collision_objects=objects;
 if(options.object_collision&&collision_objects.empty()&&!source.bodies.empty()){
#ifdef HTMR_HAND_SURFACE
  HandCavityPartsOptions cavity;cavity.min_depth_m=.001*std::max(0.,surface_settings.cavity_plug_mm);
  cavity.articulated=options.articulated_object||source.bodies.size()>1;
  collision_objects=prepare_hand_object_parts_with_cavities(source.bodies,human.frames.size(),human.surface.vertices,surface.solids,part_options,cavity);
#else
  collision_objects=prepare_hand_object_parts(source.bodies,human.frames.size(),human.surface.vertices,part_options);
#endif
 }
 if(collision_objects.empty()&&options.pseudo_object)
  collision_objects=prepare_hand_pseudo_object(human,out.anchors,options.pseudo);
 auto geometry=derive_hand_production_geometry(spec);
 DexterousHandModel model(geometry.solver,spec.urdf.string(),options.cluster_size);
 const auto init_start=Clock::now();
 auto prepared=prepare_hand_clip(geometry,model,human,solver_anchors,thumb,options.preparation,collision_objects,prior?&prior->q:nullptr);
 out.initialization_seconds=elapsed(init_start);
 if(other_hand){
  if(other_hand->size()!=prepared.inputs.size())throw std::invalid_argument("hand pipeline: other-hand frame count");
  for(size_t t=0;t<prepared.inputs.size();++t){
   if((*other_hand)[t].empty())throw std::invalid_argument("hand pipeline: empty other-hand capsules");
   prepared.inputs[t].frame.targets.other_hand=(*other_hand)[t];
  }
 }
 for(auto& in:prepared.inputs){in.frame.near_count=options.near_count;in.frame.near_mm=options.near_mm;
  in.frame.active_pads=options.active_pads;in.frame.cull_k=options.cull_k;in.frame.cull_min=options.cull_min;}
 const auto frames=prepared.inputs.size();const int nv=model.robot().nv();
 out.q_raw.resize(frames,nv);out.q_init.resize(frames,nv);out.raw_frames.reserve(frames);
 out.preparation_seconds=elapsed(start)-(prior?prior->solve_seconds:0.);start=Clock::now();
 if((resume==nullptr)!=(window==nullptr))throw std::invalid_argument("hand window: both resume and window are required");
 if(resume){
  if(options.polish)throw std::invalid_argument("hand window: original replay requires polish disabled");
  auto replay=replay_hand_window(model,prepared.inputs,resume->raw_frames,*window,options.preparation.sequence,window_options);
  out.raw_frames=std::move(replay.frames);out.window_frames_solved=replay.frames_solved;
  out.window_segments=replay.segments;out.window_unsettled=replay.unsettled;
 }else{
  auto carry=dexterous_init_hand_carry(model);
  for(size_t t=0;t<frames;++t){
   auto solved=dexterous_solve_hand_frame(model,prepared.inputs[t],carry,options.preparation.sequence);
   carry=solved.carry;out.raw_frames.push_back(std::move(solved));
  }
 }
 for(size_t t=0;t<frames;++t){
  out.q_raw.row(t)=out.raw_frames[t].carry.q.transpose();out.q_init.row(t)=prepared.inputs[t].initial_q.transpose();
 }
 out.solve_seconds=elapsed(start);start=Clock::now();
 std::optional<dexterous::MovingFrame> native_filter_frame;
 std::optional<dexterous::ContactMask> native_filter_contact;
 if(!filter_frame&&options.filter_frame=="object"&&!options.articulated_object&&source.bodies.size()==1){
  const auto& poses=source.bodies.front().poses;
  if(!poses.empty()&&poses.size()!=frames)throw std::invalid_argument("hand filter: object pose frame count");
  dexterous::MovingFrame raw;raw.rotation.resize(frames,9);raw.translation.resize(frames,3);
  for(size_t t=0;t<frames;++t){const Eigen::Matrix4d pose=poses.empty()?Eigen::Matrix4d::Identity():poses[t];
   for(int i=0;i<3;++i)for(int j=0;j<3;++j)raw.rotation(t,3*i+j)=pose(i,j);
   raw.translation.row(t)=pose.block<3,1>(0,3).transpose();
  }
  native_filter_frame=raw;
  if(options.filter_frame_window>0){
   dexterous::MovingFrame reference;reference.rotation.resize(frames,9);reference.translation=out.q_init.leftCols(3);
   native_filter_contact=dexterous::ContactMask(frames,false);Eigen::MatrixXd keypoints(frames,63);
   for(size_t t=0;t<frames;++t){const auto R=hand_card_rotation(out.q_init.block<1,3>(t,3).transpose());
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)reference.rotation(t,3*i+j)=R(i,j);
    for(const auto& pad:prepared.inputs[t].frame.targets.pads)if(pad.active)(*native_filter_contact)[t]=true;
    for(int j=0;j<21;++j)keypoints.block<1,3>(t,3*j)=human.frames[t].keypoints[j].transpose();
   }
   native_filter_frame=dexterous::smooth_pose(raw,options.filter_frame_window,3,&reference,&*native_filter_contact).frame;
   if(options.filter_frame_follow){auto weight=dexterous::follow_weight(raw,*native_filter_frame,keypoints,*native_filter_contact);
    native_filter_frame=dexterous::blend_pose(raw,*native_filter_frame,weight);}
   filter_contact=&*native_filter_contact;
  }
  filter_frame=&*native_filter_frame;
 }
 auto production_filter=options.filter;
 auto production_polish=options.polish_options;
 if(options.preparation.initializer_profile==HandInitializerProfile::ProductionFloat32){
  production_filter.production_float32=true;
  production_polish.compiled_sequence=true;
 }
 out.q=filter_hand_trajectory(out.q_raw,model.robot().lower_limits(),model.robot().upper_limits(),
   production_filter,filter_frame,filter_contact);
 out.filter_seconds=elapsed(start);
 if(options.polish){
  start=Clock::now();
  out.polished_frames=polish_hand_trajectory(model,prepared.inputs,out.q,options.preparation.sequence,production_polish);
  for(size_t t=0;t<frames;++t)out.q.row(t)=out.polished_frames[t].carry.q.transpose();
  out.polish_seconds=elapsed(start);out.solve_seconds+=out.polish_seconds;start=Clock::now();
  auto final_filter=production_filter;final_filter.enabled=true;
  final_filter.window=options.polish_filter_window>1?options.polish_filter_window:1;
  if(final_filter.window==1)final_filter.order=0;
  out.q=filter_hand_trajectory(out.q,model.robot().lower_limits(),model.robot().upper_limits(),
    final_filter,final_filter.window>1?filter_frame:nullptr);
  out.filter_seconds+=elapsed(start);
 }
#ifdef HTMR_HAND_SURFACE
 if(options.surface_iterations>0&&!surface.scene.grids.empty()){
  start=Clock::now();
  out.surface_result=polish_prepared_hand_surface(model,prepared,surface.scene,out.q,surface_settings);
  out.q=out.surface_result->q;out.surface_seconds=elapsed(start);out.solve_seconds+=out.surface_seconds;
 }
#endif
 if(prior){out.prior_solve_seconds=prior->solve_seconds;out.solve_seconds+=prior->solve_seconds;out.keypoint_result=std::move(prior->keypoint_result);}
 #ifdef HTMR_HAND_SURFACE
 out.metric_solids=std::move(surface.solids);
#endif
 return out;
}
}
