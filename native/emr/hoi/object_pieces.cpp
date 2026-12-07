#include "object_pieces.hpp"
#include "emr/dexterous/object_parts.hpp"
#include "emr/dexterous/cavity_object_parts.hpp"
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
std::vector<Points> hoi_head_object_pieces(const Points& vertices,const std::vector<Points>& raw,bool open){
 if(open)return {vertices};
 std::vector<Points> out;
 for(const auto&p:raw){if(p.size()<4)continue;Vec3 lo=p[0],hi=p[0];for(const auto&v:p){lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);}if((hi-lo).minCoeff()>1e-6)out.push_back(p);}
 return out.empty()?std::vector<Points>{vertices}:out;
}
HoiObjectPieces prepare_hoi_object_pieces(const std::vector<HandObjectBody>& bodies,
 bool open, bool pads, const HandPoints& hand_local, double depth, int width,
 const std::optional<HandCavitySolid>& existing) {
 if(bodies.empty()||width<1||!std::isfinite(depth))throw std::invalid_argument("HOI raw object pieces input");
 HoiObjectPieces out;HandObjectPartsOptions options;
 // Decompose raw geometry directly: head needs the unmodified pieces, even
 // pieces that the reduced hand-plane path would discard as degenerate.
 for(const auto&b:bodies){
  if(!b.convex_parts.empty()){out.raw.push_back(b.convex_parts);continue;}
  if(b.mesh.vertices.size()<4||b.mesh.faces.empty())throw std::invalid_argument("HOI raw object mesh empty");
  umr::ConvexMesh mesh;
  for(const auto&v:b.mesh.vertices){if(!v.allFinite())throw std::invalid_argument("HOI nonfinite mesh");mesh.vertices.push_back({v[0],v[1],v[2]});}
  for(const auto&f:b.mesh.faces){for(int j:f)if(j<0||size_t(j)>=mesh.vertices.size())throw std::invalid_argument("HOI mesh face index");mesh.faces.push_back({f[0],f[1],f[2]});}
  auto pieces=umr::decompose_coacd(mesh,options.decomposition);
  if(pieces.empty())throw std::runtime_error("HOI CoACD empty result");
  std::vector<Points> points;for(const auto&p:pieces){Points v;for(const auto&x:p.vertices)v.emplace_back(x[0],x[1],x[2]);points.push_back(std::move(v));}
  out.raw.push_back(std::move(points));
 }
 out.head.open_cavity=open;
 for(size_t b=0;b<bodies.size();++b)out.head.decomposition.push_back(hoi_head_object_pieces(bodies[b].mesh.vertices,out.raw[b],open));
 if(pads){out.pads=out.raw;
  // Original pipeline.object_pieces calls the surface preset plug independent
  // of the floating preset. Articulated objects never receive these plugs.
  if(open&&bodies.size()==1){
   auto solid=existing?*existing:build_hand_cavity_solid(bodies[0].mesh);
   if(!existing)carve_hand_cavity_pocket(solid,hand_local);
   HandCavityPartsOptions o;o.min_depth_m=.001*depth;o.max_planes=width;
   auto plug=prepare_hand_cavity_parts(solid,o);
   out.pads[0].insert(out.pads[0].end(),plug.parts.begin(),plug.parts.end());
  }
 }
 return out;
}
umr::Value hoi_hand_feasible_frames(const HandPipelineResult&r,bool keypoints){
 if(keypoints){auto f=r.keypoint_result?r.keypoint_result->feasible_frames():std::nullopt;return f?umr::Value::floating(*f):umr::Value{};}
 std::vector<bool> flags;flags.reserve(r.raw_frames.size());
 for(const auto&f:r.raw_frames)flags.push_back(f.solve.result.evaluation.violation<=0.);
 return umr::Value::floating(summarize_hand_feasibility(flags).fraction());
}
}
