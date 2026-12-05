#include "hand_pair.hpp"
#include "hand_float_fk.hpp"
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V=umr::Value;
V integer(size_t n){return V::integer(std::to_string(n));}
V window_stats(const HandPipelineResult& r){auto v=V::object();v.set("frames_solved",integer(r.window_frames_solved));v.set("segments",integer(r.window_segments));v.set("unsettled",integer(r.window_unsettled));return v;}
}
HandPairResult run_hand_pair(const HandRobotSpec& spec,const HandPairInput& right,
 const HandPairInput& left,const HandThumbMap& thumb,const HandPipelineOptions& pipeline,const HandPairOptions& pair){
 const size_t T=right.human.motion.num_frames();
 if(spec.side!="right"||T==0||left.human.motion.num_frames()!=T||right.human.motion.fps!=left.human.motion.fps)
  throw std::invalid_argument("hand pair: canonical right robot and matching nonempty clips required");
 if(pair.rounds<0||pair.window_pad<0||!std::isfinite(pair.margin_mm)||pair.margin_mm<0||
    !std::isfinite(pair.weight)||pair.weight<0||!std::isfinite(pair.window_slack_mm)||pair.window_slack_mm<0)
  throw std::invalid_argument("hand pair: invalid round/window/collision options");
 const auto geometry=derive_hand_production_geometry(spec);
 DexterousHandModel model(geometry.solver,spec.urdf.string(),pipeline.cluster_size);
 const bool windowed=pair.window&&!pipeline.polish;
 HandPipelineOptions options=pipeline;options.preparation.sequence.solve.cost.w_hh=pair.weight;
 options.preparation.sequence.solve.cost.hh_m_mm=0;
 options.surface.track_empty=windowed&&pair.rounds>0&&options.surface.surface_passes==1;
 std::optional<HandPipelineResult> prior_r,prior_l;
 if(options.init_source=="keypoints"){
  prior_r=run_hand_keypoint_prior(spec,right.human,right.contact,options);
  prior_l=run_hand_keypoint_prior(spec,left.human,left.contact,options);
 }
 auto solve=[&](const HandPairInput& in,const HandCapsuleTrajectory* other,const HandPipelineResult* resume=nullptr,const std::vector<bool>* window=nullptr){
  const auto& prior=&in==&right?prior_r:prior_l;
  auto result=run_hand_pipeline(spec,in.human,in.contact,thumb,options,in.objects,
    in.filter_frame?&*in.filter_frame:nullptr,in.filter_contact?&*in.filter_contact:nullptr,
    resume,window,pair.replay,other,prior?&prior->q:nullptr);
  if(prior){result.prior_solve_seconds=prior->solve_seconds;result.solve_seconds+=prior->solve_seconds;result.keypoint_result=prior->keypoint_result;}
  return result;
 };
 HandCapsuleTrajectory far;
 if(pair.shared_program&&pair.rounds>0){
  far.assign(T,std::vector<DexterousOtherCapsule>(geometry.solver.capsules.size()));
  for(auto& frame:far)for(auto& c:frame){c.p0=c.p1=Eigen::Vector3d::Constant(1e3);c.radius=0;}
 }
 HandPairResult out;out.right=solve(right,far.empty()?nullptr:&far);out.left_mirrored=solve(left,far.empty()?nullptr:&far);
 double total_r=out.right.solve_seconds,total_l=out.left_mirrored.solve_seconds;
 auto windows=V::array();
 for(int round=0;round<pair.rounds;++round){
  // Freeze both previous-round FK results before either solve. Left trajectories
  // are canonical mirrored, hence x-reflection puts them in the right scene.
  auto rc=hand_float_capsules(model,out.right.q,false),lc=hand_float_capsules(model,out.left_mirrored.q,true);
  auto gap=hand_capsule_gap_mm(rc,lc);if(gap.minCoeff()>=pair.margin_mm)break;
  auto other_r=hand_other_constraints(rc,lc,pair.margin_mm);
  auto lown=hand_float_capsules(model,out.left_mirrored.q,false),rother=hand_float_capsules(model,out.right.q,true);
  auto other_l=hand_other_constraints(lown,rother,pair.margin_mm);
  std::vector<bool> window;if(windowed)window=hand_pair_window(gap,pair.margin_mm,pair.window_slack_mm,pair.window_pad);
  auto nr=solve(right,&other_r,windowed?&out.right:nullptr,windowed?&window:nullptr);
  auto nl=solve(left,&other_l,windowed?&out.left_mirrored:nullptr,windowed?&window:nullptr);
  if(windowed){
   auto report=V::object(),ranges=V::array();size_t count=0;
   for(size_t t=0;t<T;){if(!window[t]){++t;continue;}const size_t start=t;while(t<T&&window[t]){++count;++t;}auto range=V::array();range.items={integer(start),integer(t)};ranges.items.push_back(std::move(range));}
   report.set("window_frames",integer(count));report.set("ranges",std::move(ranges));report.set("right",window_stats(nr));report.set("left",window_stats(nl));windows.items.push_back(std::move(report));
  }
  total_r+=nr.solve_seconds-nr.prior_solve_seconds;total_l+=nl.solve_seconds-nl.prior_solve_seconds;out.right=std::move(nr);out.left_mirrored=std::move(nl);++out.rounds_done;
 }
 out.final_gap_mm=hand_capsule_gap_mm(hand_float_capsules(model,out.right.q,false),hand_float_capsules(model,out.left_mirrored.q,true));
 out.report.set("rounds",integer(pair.rounds));out.report.set("rounds_done",integer(out.rounds_done));
 out.report.set("margin_mm",V::floating(pair.margin_mm));out.report.set("weight",V::floating(pair.weight));
 if(pair.shared_program)out.report.set("shared_program",V::logical(true));
 if(windowed){out.report.set("window",V::logical(true));out.report.set("window_pad",integer(pair.window_pad));out.report.set("window_slack_mm",V::floating(pair.window_slack_mm));out.report.set("window_rounds",std::move(windows));}
 out.right.solve_seconds_last_round=out.right.solve_seconds;
 out.left_mirrored.solve_seconds_last_round=out.left_mirrored.solve_seconds;
 out.right.solve_seconds=total_r;out.left_mirrored.solve_seconds=total_l;
 return out;
}
}
