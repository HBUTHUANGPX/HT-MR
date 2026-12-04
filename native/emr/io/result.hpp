#pragma once
#include <Eigen/Core>
#include "umr/value.hpp"
#include <filesystem>
namespace htmr::emr {
struct LocomotionResult {
 std::string robot,root_link="pelvis";
 double fps=30.;
 Eigen::MatrixXd q;
 std::vector<std::string> joint_names;
 umr::Value timing=umr::Value::object(),meta=umr::Value::object();
 void save(const std::filesystem::path&) const;
 static LocomotionResult load(const std::filesystem::path&);
};
}
