#include "hand_pipeline.hpp"
#include "object_parts.hpp"
#ifdef HTMR_HAND_SURFACE
#include "cavity_object_parts.hpp"
#endif
#include <chrono>
#include <stdexcept>
namespace htmr::emr {
HandPipelineResult run_hand_keypoints(const HandRobotSpec&spec,const NativeHumanHandInput&input,
 const HandContactSourceInput&source,const InteractionMeshSettings&settings,const HandContactPipeline&contact,int object_max_planes){
 using Clock=std::chrono::steady_clock;auto start=Clock::now();
 if(source.bodies.empty())throw std::invalid_argument("keypoints requires raw object meshes and poses");
 auto human=prepare_human_hand(input.motion,input.surface,input.mapping,spec.side);
 auto geometry=derive_hand_production_geometry(spec);DexterousHandModel model(geometry.solver,spec.urdf.string(),settings.cluster_size);
 HandObjectPartsTrace trace;HandObjectPartsOptions object_options;object_options.near_hand_m.reset();object_options.max_planes=object_max_planes;
 auto parts=prepare_hand_object_parts(source.bodies,human.frames.size(),{},object_options,&trace);
 std::vector<InteractionKeypoints>points(human.frames.size());for(size_t t=0;t<points.size();++t)for(int j=0;j<21;++j)points[t].row(j)=human.frames[t].keypoints[j].transpose();
 InteractionMeshRetargeter prior(model,settings,InteractionKeypointMap::for_robot(spec.name));
 HandPipelineResult out;
#ifdef HTMR_HAND_SURFACE
 if(settings.cavity_plug_mm>=0&&source.bodies.size()==1){
  auto solid=build_hand_cavity_solid(source.bodies[0].mesh);
  HandSurfaceSettings defaults;
  if(double(solid.cavity_voxels)/std::max(size_t(1),solid.solid_voxels)>=defaults.min_cavity_ratio){
   HandPoints local;const auto&poses=source.bodies[0].poses;
   for(size_t t=0;t<human.surface.vertices.size();++t){Eigen::Matrix4d pose=poses.empty()?Eigen::Matrix4d::Identity():poses.at(poses.size()==1?0:t);for(const auto&p:human.surface.vertices[t]){auto d=(p-pose.topRightCorner<3,1>()).eval();Eigen::Vector3d v;for(int j=0;j<3;++j)v[j]=(pose(0,j)*d[0]+pose(1,j)*d[1])+pose(2,j)*d[2];local.push_back(v);}}
   carve_hand_cavity_pocket(solid,local);out.metric_solids.emplace_back(std::move(solid));
   HandCavityPartsOptions cavity;cavity.min_depth_m=.001*settings.cavity_plug_mm;
   std::vector<HandObjectConvexBody>convex{{trace.decomposed_vertices.at(0),source.bodies[0].poses}};
   parts=prepare_hand_convex_parts_with_cavities(convex,human.frames.size(),{},out.metric_solids,object_options,cavity,&trace);
  }
 }
#endif
 // Output carries the clip's measured anchors even though the keypoint
 // objective never consumes them, matching the shared trajectory schema.
 auto weights=source.weights;
 if(!source.anchors&&source.kind==HandContactKind::Proximity&&weights.size()==0)
  weights=hand_proximity_contact(human.surface.vertices,source.bodies,source.threshold,source.ray_retry_seed).weights;
 out.anchors=source.anchors?*source.anchors:hand_anchors_from_weights(human,weights,source.kind,contact);
 out.preparation_seconds=std::chrono::duration<double>(Clock::now()-start).count();start=Clock::now();
 out.keypoint_result=prior.retarget(points,source.bodies,parts,trace.plane_widths,input.motion.fps,&trace);
 out.solve_seconds=std::chrono::duration<double>(Clock::now()-start).count();
 out.filter_seconds=out.keypoint_result->filter_seconds;
 out.q=out.keypoint_result->q;out.q_raw=out.keypoint_result->q_raw;out.q_init=out.q;
 return out;
}
}
