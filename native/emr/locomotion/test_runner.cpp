#include "runner.hpp"
#include "engine.hpp"
#include <fstream>
#include <iostream>
#include <chrono>
#include <cstdlib>
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::filesystem::path root=argv[1];
 std::ifstream f(root/"native/emr/tests/fixtures/linux-x86_64/runner-metadata.json");auto expected=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));
 htmr::emr::HumanMotion motion;motion.human_model="smplx";motion.meta.set("source",umr::Value::string("test/dance.npz"));htmr::emr::ClipParams params{{.8,.9,.1},1.,2.,3.};
 for(auto key:{"default","disabled","alternate"}){
  htmr::emr::RunnerOptions o;o.repository_root=root;
  if(std::string(key)=="disabled"){o.floor=false;o.self_collision=false;}
  if(std::string(key)=="alternate")o.spheres="fitted_collision_geoms";
  htmr::emr::LocomotionRunner runner(o);auto actual=runner.metadata(motion,params);
  if(actual.json()!=expected.find(key)->json()){std::cerr<<key<<'\n'<<actual.json()<<'\n'<<expected.find(key)->json()<<'\n';return 1;}
  if(runner.robot().nq()!=36||runner.joint_names().size()!=29)return 1;
  auto s=runner.settings(30.);
#if defined(__linux__) && defined(__x86_64__) && defined(HTMR_EMR_XLA_AVX_GEMM)
  const auto expected_profile=std::string(key)=="default"?htmr::emr::EngineProfile::WholeOfflineLinuxX64:htmr::emr::EngineProfile::Standalone;
  if(s.profile!=expected_profile)throw std::runtime_error("runner arithmetic profile selection");
  if(std::string(key)=="default"&&(s.capsule_normal_context!=htmr::emr::CapsuleNormalContext::Standalone||s.violation_cost_context!=htmr::emr::ViolationCostContext::Standalone))throw std::runtime_error("whole QP profile is selected only at trajectory boundary");
#else
  if(s.profile!=htmr::emr::EngineProfile::Standalone)throw std::runtime_error("unsupported whole profile");
#endif
  if(runner.settings(60.).profile!=htmr::emr::EngineProfile::Standalone)throw std::runtime_error("unverified frame rate profile");
  if(std::string(key)=="disabled"&&(!s.floor_spheres.empty()||!s.floor_points.empty()||!s.body_points.empty()||!s.capsule_pairs.empty()||!s.sphere_collision.pairs.empty()))return 1;
 }

 // Path spelling and asset location must not select a different arithmetic graph.
#if defined(__linux__) && defined(__x86_64__) && defined(HTMR_EMR_XLA_AVX_GEMM)
 struct TempTree {
  std::filesystem::path path=std::filesystem::temp_directory_path()/
    ("htmr-runner-profile-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  TempTree(){std::filesystem::create_directory(path);}
  ~TempTree(){std::error_code ec;std::filesystem::remove_all(path,ec);}
 } temp;
 auto check_profile=[&](const htmr::emr::RunnerOptions&o,bool whole,const char*label){
  const htmr::emr::LocomotionRunner runner(o);
  const auto expected=whole?htmr::emr::EngineProfile::WholeOfflineLinuxX64:htmr::emr::EngineProfile::Standalone;
  if(runner.settings(30.).profile!=expected)throw std::runtime_error(std::string("profile for ")+label);
 };
 htmr::emr::RunnerOptions o;o.repository_root=root;
 o.config="locomotion/smplx_to_unitree_g1.json";
 check_profile(o,true,"explicit relative default config");
 o.config=root/"configs/emr/locomotion/smplx_to_unitree_g1.json";
 check_profile(o,true,"explicit absolute default config");
 o.config_root=root/"configs/emr";
 check_profile(o,true,"explicit default config root");
 std::filesystem::copy(root/"configs/emr",temp.path/"configs",std::filesystem::copy_options::recursive);
 o.config_root=temp.path/"configs";o.config="locomotion/smplx_to_unitree_g1.json";
 check_profile(o,true,"relocated identical configs");
 o.assets_root=temp.path/"assets";
 auto urdf=o.assets_root/"robots/unitree_g1/g1_29dof_rev_1_0.urdf";
 std::filesystem::create_directories(urdf.parent_path());
 std::filesystem::copy_file(root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf",urdf);
 check_profile(o,true,"relocated identical robot assets");
 // Use the actual default name rather than assuming a collision-set spelling.
 o.spheres=htmr::emr::LocomotionRunner(htmr::emr::RunnerOptions{.repository_root=root}).robot_config().find("default_spheres")->text;
 check_profile(o,true,"explicit default sphere set");
 o.spheres.reset();
 struct RestoreEnv {
  std::optional<std::string> saved;
  RestoreEnv(){if(const char*v=std::getenv("EMR_ASSETS_DIR"))saved=v;}
  ~RestoreEnv(){if(saved)setenv("EMR_ASSETS_DIR",saved->c_str(),1);else unsetenv("EMR_ASSETS_DIR");}
 } env;
 setenv("EMR_ASSETS_DIR",o.assets_root.c_str(),1);o.assets_root.clear();
 check_profile(o,true,"environment with identical assets");
 o.assets_root=temp.path/"assets";unsetenv("EMR_ASSETS_DIR");
 const auto cfg_path=o.config_root/o.config;
 std::ifstream config_in(cfg_path);auto cfg=umr::parse_json(std::string(std::istreambuf_iterator<char>(config_in),{}));
 cfg.set("gain",umr::Value::floating(31.));
 {std::ofstream out(cfg_path);out<<cfg.json();}
 check_profile(o,false,"changed solver gain");
 std::filesystem::copy_file(root/"configs/emr/locomotion/smplx_to_unitree_g1.json",cfg_path,std::filesystem::copy_options::overwrite_existing);
 {std::ofstream out(urdf,std::ios::app);out<<"\n<!-- changed asset identity -->\n";}
 check_profile(o,false,"unverified URDF content");
 std::filesystem::copy_file(root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf",urdf,std::filesystem::copy_options::overwrite_existing);
 {std::ofstream out(o.config_root/"robots/collision/unitree_g1_capsules.yml",std::ios::app);out<<"\n# changed geometry asset identity\n";}
 check_profile(o,false,"unverified geometry content");
 std::filesystem::copy_file(root/"configs/emr/robots/collision/unitree_g1_capsules.yml",o.config_root/"robots/collision/unitree_g1_capsules.yml",std::filesystem::copy_options::overwrite_existing);
 // The validated identity must not change when files inside repository_root change.
 auto replica=temp.path/"repo";
 std::filesystem::create_directories(replica/"configs");
 std::filesystem::copy(root/"configs/emr",replica/"configs/emr",std::filesystem::copy_options::recursive);
 auto replica_urdf=replica/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf";
 std::filesystem::create_directories(replica_urdf.parent_path());
 std::filesystem::copy_file(root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf",replica_urdf);
 htmr::emr::RunnerOptions bundled;bundled.repository_root=replica;
 check_profile(bundled,true,"relocated repository");
 {std::ofstream out(replica/"configs/emr/locomotion/smplx_to_unitree_g1.json");out<<cfg.json();}
 check_profile(bundled,false,"modified bundled solver gain");
 // An unrelated broken bundled config must not prevent a valid external one loading.
 {std::ofstream out(replica/"configs/emr/locomotion/smplx_to_unitree_g1.json");out<<"invalid json";}
 o.repository_root=replica;
 check_profile(o,true,"valid external config with broken bundled config");
 std::cout<<"equivalent explicit configuration and asset selections match; changed content stays standalone\n";
#endif
 bool rejected=false;try{htmr::emr::RunnerOptions o;o.repository_root=root;o.robot="missing_robot";htmr::emr::LocomotionRunner runner(o);}catch(const std::exception&){rejected=true;}if(!rejected)return 1;
 std::cout<<"registry, overrides and original metadata match\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
