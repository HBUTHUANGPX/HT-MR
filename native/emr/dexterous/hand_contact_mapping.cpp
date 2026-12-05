#include "hand_mapping.hpp"
namespace htmr::emr {
HandMotionResult map_hand_contact_motion(const HandRobotSpec&spec,const NativeHumanHandInput&input,const HandContactSourceInput&source,const HandThumbMap&thumb,const HandPreparationOptions&options,const HandContactPipeline&cfg,const std::vector<DexterousHandFrame>&objects){
 auto human=prepare_human_hand(input.motion,input.surface,input.mapping,spec.side);
 Eigen::MatrixXd weights=source.weights;
 if(!source.bodies.empty()){
  if(source.kind!=HandContactKind::Proximity||weights.size())throw std::invalid_argument("proximity bodies require proximity kind and no precomputed weights");
  if(objects.empty())throw std::invalid_argument("raw proximity bodies need collision object frames; part preparation boundary is explicit");
  weights=hand_proximity_contact(human.surface.vertices,source.bodies,source.threshold,source.ray_retry_seed).weights;
 }
 HandMotionResult out;out.anchors=hand_anchors_from_weights(human,weights,source.kind,cfg);
 auto geometry=derive_hand_production_geometry(spec);DexterousHandModel model(geometry.solver,spec.urdf.string());
 out.prepared=prepare_hand_clip(geometry,model,human,out.anchors,thumb,options,objects);
 auto carry=dexterous_init_hand_carry(model);for(auto&in:out.prepared.inputs){auto f=dexterous_solve_hand_frame(model,in,carry,options.sequence);carry=f.carry;out.frames.push_back(std::move(f));}return out;
}
}
