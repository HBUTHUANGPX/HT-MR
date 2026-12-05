#pragma once
#include <Eigen/Core>
#include "umr/value.hpp"
#include <filesystem>
namespace htmr::emr {
// Python json.dumps(sort_keys=True, ensure_ascii=True), without a final newline.
// indent=-1 uses default single-line separators; nonnegative indent pretty-prints.
std::string result_json(const umr::Value&, int indent=-1);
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
