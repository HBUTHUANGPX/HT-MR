#pragma once
#include "assembly.hpp"
#include <vector>
namespace htmr::emr {
struct TrackedFrame { Eigen::Vector3d position,target; Eigen::Matrix3d rotation,target_rotation; Eigen::MatrixXd Jv,Jw; double gain_position=1,gain_rotation=1,weight_position=1,weight_rotation=1; };
Eigen::Vector4d frax_matrix_quaternion(const Eigen::Matrix3d&);
TaskRows frame_task(const std::vector<TrackedFrame>&);
}
