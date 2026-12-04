#pragma once
#include <Eigen/Core>
#include "umr/value.hpp"
#include <optional>
namespace htmr::emr {
struct HumanMotion {
 std::string human_model;
 double fps=30.,rest_ground=0.,floor_z=0.;
 std::vector<std::string> joint_names;
 std::vector<int> parents;
 std::vector<Eigen::Vector3d> positions;
 std::vector<Eigen::Matrix3d> rotations;
 std::vector<Eigen::Vector3d> rest_positions;
 Eigen::Vector3d rest_up{0.,1.,0.};
 umr::Value meta=umr::Value::object();
 void validate() const;
 std::size_t num_frames() const;
 int index(const std::string&) const;
 Eigen::Vector3d rest_point(const std::vector<std::string>&) const;
 double rest_height(const std::string&) const;
 HumanMotion slice(int start=0,std::optional<int> stop={},int step=1) const;
 HumanMotion resample(double target_fps) const;
};
}
