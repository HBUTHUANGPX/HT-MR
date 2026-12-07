#pragma once
#include "pipeline.hpp"
#include "result.hpp"
#include "emr/config/config.hpp"
namespace htmr::emr {
struct RunnerOptions {
 std::filesystem::path repository_root,config_root,assets_root;
 std::string robot="unitree_g1",human_model="smplx";
 std::filesystem::path config;
 std::optional<std::string> spheres;
 std::optional<bool> floor;
 bool self_collision=true;
 bool fast=false;
 std::optional<int> fast_steps;
 std::optional<double> fast_tol; // QP eps_abs, only with fast=true.
};
class LocomotionRunner {
public:
 explicit LocomotionRunner(RunnerOptions);
 // Accept the normalized task configuration used by HOI's body-only solve.
 LocomotionRunner(RunnerOptions,ConfigValue normalized_config);
 const RobotKinematics& robot() const {return robot_;}
 const ConfigValue& config() const {return config_;}
 const ConfigValue& robot_config() const {return robot_config_;}
 const ResolvedEngineGeometry& geometry() const {return geometry_;}
 const std::vector<std::string>& joint_names() const {return joint_names_;}
 const RunnerOptions& options() const {return options_;}
 EngineSettings settings(double fps) const;
 umr::Value metadata(const HumanMotion&,const ClipParams&) const;
private:
 RunnerOptions options_;
 RobotKinematics robot_;
 ConfigValue config_,robot_config_;
 ResolvedEngineGeometry geometry_;
 std::vector<std::string> joint_names_;
 std::string robot_config_path_;
 bool whole_offline_profile_=false;
};
}
