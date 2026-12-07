#include "object_trajectory.hpp"
#include "object_feedback.hpp"
#include "reference_comparison.hpp"
#include "numpy_math.hpp"
#ifdef HTMR_HOI_HUMAN_OBJECT
#include "human_object.hpp"
#endif
#include <nlohmann/json.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
using namespace htmr::emr::hoi;
using json=nlohmann::json;
namespace {
std::filesystem::path model_root;
void require(bool ok,const std::string&m){if(!ok)throw std::runtime_error(m);}
Vec3 point(const json&j){require(j.size()==3,"fixture point size");return {j[0].get<double>(),j[1].get<double>(),j[2].get<double>()};}
Points points(const json&j){Points out;for(const auto&v:j)out.push_back(point(v));return out;}
std::vector<Pose> poses(const json&j){std::vector<Pose> out;for(const auto&p:j){require(p.size()==4,"fixture pose rows");Pose a;for(int i=0;i<4;++i){require(p[i].size()==4,"fixture pose cols");for(int k=0;k<4;++k)a(i,k)=p[i][k].get<double>();}out.push_back(a);}return out;}
double scalar(const json&j){if(j.is_string()){require(j=="inf","unexpected fixture nonfinite");return std::numeric_limits<double>::infinity();}return j.get<double>();}
struct Check {
  test::Comparison total;
  std::map<std::string,test::Comparison> stages;
  bool exact=false;
  std::size_t invalid=0;
  std::string first;
  void value(double a,const json&e,const std::string&stage,bool distance=false){
    double b=scalar(e);bool same=total.observe(a,b,distance);stages[stage].observe(a,b,distance);
    bool finite=std::isfinite(a)&&std::isfinite(b);
    bool valid=(finite&&std::abs(a-b)<=2e-12+2e-12*std::abs(b)) || (distance&&std::isinf(a)&&a==b);
    if(!valid)++invalid;
    if(first.empty()&&(!valid||(exact&&!same))){first=stage;std::cout<<std::setprecision(17)<<"first difference "<<stage<<" actual="<<a<<" expected="<<b<<'\n';}
  }
  void vector(const Vector&a,const json&e,const std::string&s,bool distance=false){require(a.size()==static_cast<Eigen::Index>(e.size()),s+" vector shape");for(int i=0;i<a.size();++i)value(a(i),e[i],s,distance);}
  void points_(const Points&a,const json&e,const std::string&s){require(a.size()==e.size(),s+" points shape");for(size_t t=0;t<a.size();++t)for(int k=0;k<3;++k)value(a[t](k),e[t][k],s);}
  void poses_(const std::vector<Pose>&a,const json&e,const std::string&s){require(a.size()==e.size(),s+" poses shape");for(size_t t=0;t<a.size();++t)for(int i=0;i<4;++i)for(int k=0;k<4;++k)value(a[t](i,k),e[t][i][k],s);}
};
void run(const json&j,Check&check){
  MeshClip clip;clip.fps=j.at("fps");clip.object_poses=poses(j.at("object_poses"));
  for(const auto&p:j.at("parts"))clip.parts.push_back({points(p.at("vertices")),poses(p.at("poses"))});
  if(!j.at("table_vertices").is_null())clip.table=Table{points(j.at("table_vertices")),poses(j.at("table_poses"))};
  ObjectGeometry geometry(std::move(clip));SceneMap scene{j.at("scene").at("scale").get<double>(),point(j.at("scene").at("offset"))};
  std::array<HandTrajectoryInput,2> hands;
  for(int s=0;s<2;++s){const auto&h=j.at("hands")[s];hands[s].world_palms=poses(h.at("palms"));for(const auto&v:h.at("vertices"))hands[s].world_vertices.push_back(points(v));for(const auto&v:h.at("contact"))hands[s].contact.push_back(v.get<bool>());}
  const auto&cfg=j.at("config");ObjectTrajectoryOptions options;
  options.near_m=cfg.at("near_m");options.far_m=cfg.at("far_m");options.near_position_sigma=cfg.at("near_pos_sigma_frames");options.near_rotation_sigma=cfg.at("near_rot_sigma_frames");options.free_sigma=cfg.at("free_sigma_frames");options.contact_ramp=cfg.at("contact_ramp");options.palm_free_scale=cfg.at("palm_free_scale");options.rest_speed=cfg.at("rest_speed_mps");
  const auto refined=j.at("refined_delta").is_null()?Points{}:points(j.at("refined_delta"));
  const auto feedback=j.at("feedback").is_null()?std::vector<Pose>{}:poses(j.at("feedback"));
  ObjectTrajectoryResult actual;
  if(j.contains("human_input")){
#ifdef HTMR_HOI_HUMAN_OBJECT
    require(!model_root.empty(),"human object fixture requires --models directory");
    std::array<HumanObjectHand,2> human_hands;
    for(int s=0;s<2;++s){const auto&q=j.at("hands")[s].at("floating_q");human_hands[s].floating_q.resize(q.size(),q[0].size());for(size_t t=0;t<q.size();++t)for(size_t k=0;k<q[t].size();++k)human_hands[s].floating_q(t,k)=q[t][k];human_hands[s].world_vertices=hands[s].world_vertices;human_hands[s].contact=hands[s].contact;}
    HumanObjectRobot robot;robot.leg_length=j.at("robot_leg");robot.ankle_height=j.at("robot_ankle");for(int r=0;r<3;++r)for(int c=0;c<3;++c)robot.left_hand_mirror(r,c)=j.at("hand_mirror")[r][c];
    const auto names=j.at("head_names").get<std::vector<std::string>>();
    auto result=human_object_from_npz(j.at("human_input").get<std::string>(),model_root,geometry,human_hands,robot,names,options,refined,feedback);
    check.value(result.human_leg,j.at("expected").at("human_leg"),"human_leg");check.value(result.ankle_height,j.at("expected").at("ankle"),"ankle");check.value(result.scene.scale,j.at("scene").at("scale"),"scene");for(int k=0;k<3;++k)check.value(result.scene.offset(k),j.at("scene").at("offset")[k],"scene");
    for(int s=0;s<2;++s)check.poses_(result.world_palms[s],j.at("hands")[s].at("palms"),"floating_palms");
    require(result.arm_directions.size()==j.at("expected").at("arm_directions").size(),"arm target frames");
    for(size_t t=0;t<result.arm_directions.size();++t)for(int s=0;s<2;++s)for(int b=0;b<2;++b)for(int k=0;k<3;++k)check.value(result.arm_directions[t][s][b](k),j.at("expected").at("arm_directions")[t][s][b][k],"arm_directions");
    require(result.head_points.size()==j.at("expected").at("head_points").size(),"head target frames");for(size_t t=0;t<result.head_points.size();++t)check.points_(result.head_points[t],j.at("expected").at("head_points")[t],"head_points");
    actual=std::move(result.object);
#else
    throw std::runtime_error("reference requires native htmr-emr-motion and HOI assets targets");
#endif
  }else actual=object_trajectory(geometry,scene,hands,options,refined,feedback);
  const auto&e=j.at("expected");
  require(geometry.hulls().size()==e.at("hulls").size(),"hull count");
  for(size_t p=0;p<geometry.hulls().size();++p){const auto&h=geometry.hulls()[p];const auto&he=e.at("hulls")[p];require(h.indices==he.at("indices").get<std::vector<size_t>>() && h.degenerate==he.at("degenerate").get<bool>(),"hull original order / degeneracy mismatch");check.points_(h.vertices,he.at("vertices"),"hull");}
  check.vector(lowest_points(geometry.clip()),e.at("low"),"lowest");check.points_(actual.delta,e.at("delta"),"placement");
  for(int s=0;s<2;++s){const auto&a=actual.hands[s];const auto&h=e.at("hands")[s];
    check.poses_(a.smoothed,h.at("smoothed"),"off_contact");check.poses_(a.near,h.at("near"),"near");check.poses_(a.free,h.at("free"),"free");check.poses_(a.target,h.at("target"),"target");
    check.vector(a.contact_blend,h.at("contact_blend"),"contact_blend");check.vector(a.distance,h.at("distance"),"distance",true);check.vector(a.blend,h.at("blend"),"blend");check.vector(a.weight,h.at("weight"),"weight");
    check.vector(geometry.hand_distance(hands[s].world_vertices),h.at("all_distance"),"unbounded_distance",true);
    check.poses_(smooth_object_poses(hands[s].world_palms,1.3),h.at("smooth"),"smooth");
  }
  check.poses_(actual.stage1_object,e.at("stage1_object"),"stage1_object");check.poses_(actual.object_poses,e.at("object_poses"),"final_object");
  require(actual.stage1_parts.size()==e.at("stage1_parts").size() && actual.part_poses.size()==e.at("part_poses").size(),"part result shape");
  for(size_t p=0;p<actual.part_poses.size();++p){check.poses_(actual.stage1_parts[p],e.at("stage1_parts")[p],"stage1_parts");check.poses_(actual.part_poses[p],e.at("part_poses")[p],"final_parts");}
  require(bool(actual.hold)==!e.at("hold").is_null(),"rest hold activation mismatch");if(actual.hold)check.points_(actual.hold->offsets,e.at("hold"),"hold");
  if(j.contains("feedback_probes"))for(const auto&probe:j.at("feedback_probes")){
    std::array<std::vector<Pose>,2> achieved,near;Matrix blend(actual.hands[0].blend.size(),2);std::optional<Matrix> other;
    if(!probe.at("other").is_null()){other=Matrix(blend.rows(),2);for(int t=0;t<blend.rows();++t)for(int s=0;s<2;++s)(*other)(t,s)=probe.at("other")[t][s];}
    for(int s=0;s<2;++s){achieved[s]=poses(probe.at("achieved")[s]);near[s]=actual.hands[s].near;blend.col(s)=actual.hands[s].blend;}
    auto fb=object_feedback(geometry.clip(),scene,probe.at("mode")=="none"?FeedbackMode::None:FeedbackMode::Shift,achieved,near,blend,actual.delta,other);
    require(bool(fb)==!probe.at("expected").is_null(),"feedback activation mismatch");
    if(fb){check.poses_(fb->transforms,probe.at("expected"),"feedback");const auto&diag=probe.at("diag");check.value(fb->shift_mm_max,diag.at("feedback_shift_mm_max"),"feedback_diag");check.value(fb->shift_mm_median_held,diag.at("feedback_shift_mm_median_held"),"feedback_diag");require(fb->held_frames==diag.at("feedback_held_frames").get<int>(),"held frame count");}
    ObjectFeedbackInput request{probe.at("mode")=="none"?FeedbackMode::None:FeedbackMode::Shift,achieved,other.has_value()};
    const auto chain=object_trajectory(geometry,scene,hands,options,refined,{},{},&request);
    check.poses_(chain.object_poses,probe.at("chain_object"),"feedback_chain_object");
    for(size_t p=0;p<chain.part_poses.size();++p)check.poses_(chain.part_poses[p],probe.at("chain_parts")[p],"feedback_chain_parts");
    require(bool(chain.hold)==!probe.at("chain_hold").is_null(),"feedback chain hold activation");if(chain.hold)check.points_(chain.hold->offsets,probe.at("chain_hold"),"feedback_chain_hold");
  }
}
void report(const std::string&name,const test::Comparison&s){std::cout<<std::setprecision(17)<<name<<" values="<<s.compared<<" differing_values="<<s.differing_values<<" differing_bytes="<<s.differing_bytes<<" max_abs="<<s.max_abs<<" invalid_nonfinite="<<s.nonfinite<<'\n';}
}
int main(int argc,char**argv){try{
  require(argc>=2,"usage: test-object-reference fixture.json [--exact] [--models directory]");
  std::cout<<"HOI elementary_math="<<(numpy_exp_uses_svml()?"numpy-2.5.5-svml-avx512":"scalar-libm")<<'\n';
  Check check;for(int i=2;i<argc;++i){const std::string arg=argv[i];if(arg=="--exact")check.exact=true;else if(arg=="--models" && i+1<argc)model_root=argv[++i];else throw std::runtime_error("unknown/incomplete argument "+arg);}
  std::ifstream file(argv[1]);require(bool(file),"cannot open fixture");json j;file>>j;
  require(j.at("provenance").at("source_commit")=="67ad41c3997b810b0a6b779155f7d9dd57928074","source revision mismatch");
  for(const auto&c:j.at("cases")){std::cout<<c.at("name").get<std::string>()<<'\n';run(c,check);}
  for(const auto&[name,s]:check.stages)report(name,s);report(check.exact?"EXACT":"FORMULA",check.total);
  std::cout<<"out_of_tolerance="<<check.invalid<<'\n';return check.invalid||check.total.nonfinite||(check.exact&&check.total.differing_bytes)?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
