#include "hand_pipeline.hpp"
#include <fstream>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V=umr::Value;
double number(const V& v){
 if(v.kind!=V::Kind::Integer&&v.kind!=V::Kind::Float)throw std::invalid_argument("hand config: number required");
 const double x=v.kind==V::Kind::Float?v.real:std::stod(v.text);
 if(!std::isfinite(x))throw std::invalid_argument("hand config: nonfinite number");return x;
}
void numbers(const V& object,std::initializer_list<std::pair<const char*,double*>> fields){
 for(const auto& [name,destination]:fields)if(const auto* v=object.find(name))*destination=number(*v);
}
void integers(const V& object,std::initializer_list<std::pair<const char*,int*>> fields){
 for(const auto& [name,destination]:fields)if(const auto* v=object.find(name)){
  const double x=number(*v);if(x!=std::floor(x)||x<std::numeric_limits<int>::min()||x>std::numeric_limits<int>::max())
   throw std::invalid_argument(std::string("hand config: invalid integer ")+name);*destination=static_cast<int>(x);
 }
}
void logical(const V& object,const char* name,bool& destination){if(const auto* v=object.find(name)){
 if(v->kind!=V::Kind::Bool)throw std::invalid_argument(std::string("hand config: boolean required ")+name);destination=v->boolean;}}
std::string string(const V& object,const char* name,const std::string& fallback){const auto* v=object.find(name);if(!v)return fallback;
 if(v->kind!=V::Kind::String)throw std::invalid_argument(std::string("hand config: string required ")+name);return v->text;}
const V& object(const V& root,const std::string& key){const auto* v=root.find(key);
 if(!v||v->kind!=V::Kind::Object)throw std::invalid_argument("hand config: missing object "+key);return *v;}
}
HandPipelineOptions load_hand_pipeline_options(const std::filesystem::path& path,const std::string& variant,bool mesh_object){
 std::ifstream f(path);if(!f)throw std::invalid_argument("cannot read hand task config: "+path.string());
 const auto task=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
 return hand_pipeline_options(task,variant,mesh_object);
}
HandPipelineOptions hand_pipeline_options(const V& task,const std::string& variant,bool mesh_object){
 const auto& objective=object(task,"objective");const auto& settings=object(object(object(task,"frax"),"variants"),(variant=="keypoints"||variant=="interaction_mesh")?"fast":variant);
 HandPipelineOptions out;out.variant=variant;out.settings=settings;
 auto& p=out.preparation;auto& seq=p.sequence;auto& solve=seq.solve;auto& c=solve.cost;
 numbers(objective,{{"w_c",&c.w_c},{"w_fix",&c.w_fix},{"lam",&c.lam},{"r_mm",&c.r_mm},
  {"w_tip",&c.w_tip},{"w_n",&c.w_n},{"w_b",&c.w_b},{"w_theta",&c.w_theta},{"w_t",&c.w_t},
  {"w_omega",&c.w_omega},{"w_self",&c.w_self},{"m_mm",&c.m_mm},{"eps_mm",&c.eps_mm},
  {"delta_max_mm",&c.delta_max_mm},{"rho_gain",&p.rho_gain},{"alpha_proximal",&p.alpha[0]},
  {"alpha_middle",&p.alpha[1]},{"alpha_distal",&p.alpha[2]},{"alpha_palm",&p.alpha[3]},
  {"vel_cap_theta_rad",&seq.joint_cap},{"vel_cap_t_m",&seq.translation_cap},{"warm_start_prev",&seq.warm_start_previous}});
 c.w_obj=mesh_object?14.:3.5;
 if(const auto* v=objective.find(mesh_object?"w_obj_mesh":"w_obj_pseudo"))c.w_obj=number(*v);
 if(const auto* v=objective.find("w_obj");v&&v->kind!=V::Kind::Null)c.w_obj=number(*v);
 numbers(settings,{{"tol",&solve.tolerance},{"cost_scale",&solve.cost_scale},{"penalty",&solve.penalty},
  {"penalty_true",&solve.penalty_true},{"regularization",&solve.regularization},{"damping",&solve.damping},
  {"margin_mm",&solve.margin_mm},{"near_mm",&out.near_mm},{"dt_min",&solve.minimum_radius},
  {"qp_tol",&solve.qp.eps_abs},{"tr_shrink",&solve.shrink},{"tr_init",&solve.radius},
  {"tr_t_m",&solve.trust_translation},{"tr_rot_rad",&solve.trust_rotation},{"tr_joint_rad",&solve.trust_joint},
  {"stop_rel",&solve.stop_relative},{"prior_wt",&seq.prior_wt},{"adapt_lo",&p.adapt_low},{"adapt_hi",&p.adapt_high},
  {"free_wt",&seq.free_wt},{"free_wr",&seq.free_wr},{"free_wj",&seq.free_wj},
  {"contact_wt",&seq.contact_wt},{"contact_wr",&seq.contact_wr},{"contact_wj",&seq.contact_wj},
  {"follow_cap",&p.follow_cap},{"smooth_follow",&seq.smooth_follow},{"w_orient",&c.w_orient},
  {"orient_cos_lo",&p.orientation_low},{"orient_cos_hi",&p.orientation_high},
  {"polish_t_m",&out.polish_options.translation_box},{"polish_joint_rad",&out.polish_options.joint_box},
  {"polish_wt",&out.polish_options.translation_weight},{"polish_wr",&out.polish_options.rotation_weight},
  {"polish_wj",&out.polish_options.joint_weight}});
 integers(settings,{{"max_iters",&seq.max_iterations},{"free_iters",&seq.free_iterations},{"free_ramp",&p.free_ramp},
  {"k_near",&out.near_count},{"active_pads",&out.active_pads},{"cull_k",&out.cull_k},{"cull_min",&out.cull_min},
  {"cluster_size",&out.cluster_size},{"polish_iters",&out.polish_options.iterations},
  {"polish_sg_window",&out.polish_filter_window},{"surface_iters",&out.surface_iterations}});
 integers(settings,{{"filter_frame_window",&out.filter_frame_window}});
 logical(settings,"filter_frame_follow",out.filter_frame_follow);
 out.filter_frame=string(settings,"filter_frame","world");
 if(out.filter_frame!="world"&&out.filter_frame!="object")throw std::invalid_argument("hand config: unknown filter_frame");
 integers(objective,{{"sg_window",&out.filter.window},{"sg_order",&out.filter.order},{"pseudo_min_points",&out.pseudo.min_points}});
 if(const auto* v=objective.find("pseudo_min_inradius_mm"))out.pseudo.min_inradius=number(*v)*.001;
 logical(objective,"use_filter",out.filter.enabled);logical(settings,"polish",out.polish);
 logical(settings,"lazy_merit",solve.lazy_merit);logical(settings,"plane_buckets",out.pseudo.plane_buckets);
 out.filter.mode=dexterous::savgol_mode(string(objective,"sg_mode","interp"));
 out.init_source=string(settings,"init_source","geometric");
 auto& surface=out.surface;surface.surface_iters=out.surface_iterations;surface.m_mm=c.m_mm;
 integers(settings,{{"surface_k",&surface.surface_k},{"surface_passes",&surface.surface_passes},
  {"surface_sg_window",&surface.surface_sg_window},{"surface_nonzero_size",&surface.surface_nonzero_size}});
 numbers(settings,{{"surface_tol_mm",&surface.surface_tol_mm},{"surface_w_pen",&surface.surface_w_pen},
  {"surface_w_gap",&surface.surface_w_gap},{"surface_wt",&surface.surface_wt},{"surface_wt_bodies",&surface.surface_wt_bodies},
  {"surface_wr",&surface.surface_wr},{"surface_wj",&surface.surface_wj},{"surface_reach_mm",&surface.surface_reach_mm},
  {"surface_w_self",&surface.surface_w_self},{"surface_skip_far_mm",&surface.surface_skip_far_mm},
  {"surface_sample_frac",&surface.surface_sample_frac},{"surface_info_lambda",&surface.surface_info_lambda},
  {"anchor_max_depth_mm",&surface.anchor_max_depth_mm},{"anchor_min_depth_mm",&surface.anchor_min_depth_mm},
  {"anchor_pull_mm",&surface.anchor_pull_mm},{"cavity_plug_mm",&surface.cavity_plug_mm}});
 logical(settings,"surface_monotone",surface.surface_monotone);logical(settings,"anchor_band_bodies",surface.anchor_band_bodies);
  if(const auto* v=settings.find("hard_delta_max_mm");v&&number(*v)>=0)c.delta_max_mm=number(*v);
 surface.surface_smooth=string(settings,"surface_smooth",surface.surface_smooth);
 surface.surface_smooth_bodies=string(settings,"surface_smooth_bodies",surface.surface_smooth_bodies);
 p.orientation_gate=c.w_orient>0;
 return out;
}
}
