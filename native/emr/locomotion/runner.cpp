#include "runner.hpp"
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#if defined(__linux__) && defined(__x86_64__) && defined(HTMR_EMR_XLA_AVX_GEMM)
#include <openssl/sha.h>
#endif
namespace htmr::emr {
namespace {
using V=umr::Value;
const V& field(const V&v,const char*key){auto*p=v.find(key);if(!p)throw std::invalid_argument(std::string("missing runner field: ")+key);return *p;}
V read_json(const std::filesystem::path&p){std::ifstream f(p);if(!f)throw std::runtime_error("config not found: "+p.string());return umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));}
std::string display_path(const std::filesystem::path&p,const std::filesystem::path&root){auto rel=std::filesystem::canonical(p).lexically_relative(std::filesystem::canonical(root));return rel.empty()||*rel.begin()==".."?p.filename().generic_string():rel.generic_string();}
V links(const std::vector<LinkFloorPoints>&points){V result=V::array();for(const auto&p:points)result.items.push_back(V::string(p.link));return result;}
#if defined(__linux__) && defined(__x86_64__) && defined(HTMR_EMR_XLA_AVX_GEMM)
std::string digest(const std::string& bytes){
 unsigned char hash[SHA256_DIGEST_LENGTH];
 if(!SHA256(reinterpret_cast<const unsigned char*>(bytes.data()),bytes.size(),hash))return {};
 constexpr char hex[]="0123456789abcdef";std::string result;result.reserve(64);
 for(unsigned char c:hash){result+=hex[c>>4];result+=hex[c&15];}return result;
}
bool file_matches(const std::filesystem::path& path,const char* expected){
 std::ifstream file(path,std::ios::binary);if(!file)return false;
 const std::string bytes(std::istreambuf_iterator<char>(file),{});
 return !file.bad()&&digest(bytes)==expected;
}
bool matches_bundled_profile(const RunnerOptions& options,V config,const V& robot,const std::filesystem::path& urdf){
 if(options.robot!="unitree_g1"||(options.human_model!="smplx"&&options.human_model!="soma")||
    !options.floor.value_or(true)||!options.self_collision)return false;
 // Fixed identities of the inputs validated against the original full graph.
 // Never compare against mutable repository defaults: those could compare to themselves.
 // See docs/evidence/ubuntu-review-round2/profile-identity.json for provenance.
 // Display paths are metadata; ordered mappings remain part of the fingerprint.
 config.set("path",V{});
 const char* expected_config=options.human_model=="smplx"
   ?"d3ccd51b24fefb47bfcc60496b9423343df23e0a9a4317dda4be25a292a2ff4d":"2388d2779e8e703ddba8ddd0409b57334eae4e7078d69e3a9e4e4689dd9c8f55";
 if(digest(config.json())!=expected_config||digest(robot.json())!="f4886b7ccf5b1eaedd3b623455a27bf7e030ed86becef9aa85b786fb4068dc3b")return false;
 const std::pair<const char*,const char*> assets[]={
  {"robots/collision/unitree_g1_floor_points.yml","aa0dabb4f7e4d84ab73cf31dd49406ba92d4f2ed60ebb3c1e56c7dd85f8be1d4"},
  {"robots/collision/unitree_g1_capsules.yml","fc6a02924c77b3d6c9c374595f3b9e86dd81a3dd7390054ece981d60d70003b9"},
  {"robots/collision/unitree_g1.yml","31f82b44e641e9721e7d16003da935acb4eed9df386341fcb5fc3e0be89e00e6"},
  {"robots/collision/unitree_g1_collision_geoms.yml","48ebf9ede795a5f6bb8fc0584539ce52c78c3afc898be1b32ed4125107857d16"}
 };
 for(const auto& [path,hash]:assets)if(!file_matches(options.config_root/path,hash))return false;
 return file_matches(urdf,"4da84b77066e49e925bdfa9e616a2abd64696778d40f46ad65309b24213265fd");
}
#endif
}
LocomotionRunner::LocomotionRunner(RunnerOptions options):LocomotionRunner(std::move(options),ConfigValue{}){}
LocomotionRunner::LocomotionRunner(RunnerOptions options,ConfigValue normalized):options_(std::move(options)){
 namespace fs=std::filesystem;
 if(!options_.fast&&(options_.fast_steps||options_.fast_tol))
  throw std::invalid_argument("fast_steps and fast_tol require fast=true");
 if(options_.fast_steps&&*options_.fast_steps!=1&&*options_.fast_steps!=2)
  throw std::invalid_argument("fast_steps must be 1 or 2");
 if(options_.fast_tol&&(!std::isfinite(*options_.fast_tol)||*options_.fast_tol<=0.))
  throw std::invalid_argument("fast_tol must be finite and positive");
 if(options_.fast&&!fast_solver_available())
  throw std::runtime_error("FAST requires an enabled AVX2/FMA backend and compatible CPU");
 if(options_.repository_root.empty())options_.repository_root=fs::current_path();
 options_.repository_root=fs::absolute(options_.repository_root).lexically_normal();
 if(options_.config_root.empty())options_.config_root=options_.repository_root/"configs/emr";
 fs::path robot_path=options_.robot;
 if(!fs::exists(robot_path)){
  if(robot_path.extension().empty())robot_path=fs::path("robots")/(options_.robot+".json");
  robot_path=options_.config_root/robot_path;
 }
 robot_config_=read_json(robot_path);robot_config_path_=display_path(robot_path,options_.config_root);
 options_.robot=field(robot_config_,"name").text;
 if(options_.config.empty())options_.config=fs::path("locomotion")/(options_.human_model+"_to_"+options_.robot+".json");
 config_=normalized.kind==V::Kind::Null?load_locomotion_config(options_.config,options_.config_root):std::move(normalized);
 if(field(config_,"human_model").text!=options_.human_model)throw std::invalid_argument("locomotion config and motion human models differ");
 if(field(config_,"robot").text!=options_.robot)throw std::invalid_argument("locomotion config and robot differ");
 if(options_.spheres){if(!field(robot_config_,"collision_spheres").find(*options_.spheres))throw std::invalid_argument("unknown collision sphere set: "+*options_.spheres);robot_config_.set("default_spheres",V::string(*options_.spheres));}
 const bool implicit_assets=options_.assets_root.empty()&&!std::getenv("EMR_ASSETS_DIR");
 if(options_.assets_root.empty())options_.assets_root=std::getenv("EMR_ASSETS_DIR")?fs::path(std::getenv("EMR_ASSETS_DIR")):options_.repository_root/"assets";
 if(options_.assets_root.is_relative())options_.assets_root=options_.repository_root/options_.assets_root;
 fs::path urdf=options_.assets_root/field(robot_config_,"urdf").text;
 // The bundled G1 URDF is the same source asset used by the differential runner.
 // Explicit asset roots always take precedence and are never silently replaced.
 if(!fs::exists(urdf)&&implicit_assets&&field(robot_config_,"urdf").text=="robots/unitree_g1/g1_29dof_rev_1_0.urdf")urdf=options_.repository_root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf";
 if(!fs::is_regular_file(urdf))throw std::runtime_error("robot URDF not found: "+urdf.string());
 for(const auto&[name,child]:field(robot_config_,"joint_to_child").entries)joint_names_.push_back(name);
 robot_=RobotKinematics::from_urdf(urdf.string(),joint_names_);
 geometry_=resolve_geometry_assets(robot_,config_,robot_config_,options_.config_root);
 // Equivalent explicit paths and relocated byte-identical assets use the same graph.
 // Changed configuration/asset contents retain the unverified standalone profile.
#if defined(__linux__) && defined(__x86_64__) && defined(HTMR_EMR_XLA_AVX_GEMM)
 whole_offline_profile_=matches_bundled_profile(options_,config_,robot_config_,urdf);
#endif
}
EngineSettings LocomotionRunner::settings(double fps) const {
 auto settings=configure_engine(robot_,config_,robot_config_,fps,geometry_,options_.floor,options_.self_collision);
 if(options_.fast){
  settings.fast=true;
  if(options_.fast_steps)settings.trajectory.steps=*options_.fast_steps;
  if(options_.fast_tol)settings.trajectory.qp.eps_abs=*options_.fast_tol;
 }
#if defined(__linux__) && defined(__x86_64__) && defined(HTMR_EMR_XLA_AVX_GEMM)
 if(whole_offline_profile_&&fps==30.&&(settings.trajectory.steps==2||(settings.fast&&settings.trajectory.steps==1))&&
    settings.collision_rows==32&&settings.capsule_pairs.size()>32)
  settings.profile=EngineProfile::WholeOfflineLinuxX64;
#endif
 return settings;
}
umr::Value LocomotionRunner::metadata(const HumanMotion&motion,const ClipParams&params) const {
 if(motion.human_model!=options_.human_model)throw std::invalid_argument("one body model per runner");
 V meta=V::object(),clip=V::object();
 meta.set("human_model",V::string(motion.human_model));meta.set("human_meta",motion.meta);
 meta.set("config",field(config_,"path"));meta.set("robot_config",V::string(robot_config_path_));
 meta.set("spheres",field(robot_config_,"default_spheres"));meta.set("self_collision",V::logical(options_.self_collision));
 meta.set("floor_constraint",V::logical(options_.floor.value_or(field(field(config_,"floor"),"constraint").truth())));
 clip.set("leg_scale",V::floating(params.scale.leg));clip.set("upper_scale",V::floating(params.scale.upper));clip.set("floor_dz",V::floating(params.scale.drop));
 clip.set("human_leg",V::floating(params.human_leg));clip.set("human_upper",V::floating(params.human_upper));clip.set("human_ankle_height",V::floating(params.human_ankle));meta.set("clip_params",clip);
 if(!geometry_.floor_points.empty())meta.set("floor_point_links",links(geometry_.floor_points));
 if(!geometry_.body_points.empty())meta.set("floor_body_point_links",links(geometry_.body_points));
 return meta;
}
}
