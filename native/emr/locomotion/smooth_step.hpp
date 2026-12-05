#pragma once
#include "step.hpp"
#include <optional>
namespace htmr::emr {
struct SmoothState { State state; Eigen::MatrixXd previous_velocity; Eigen::VectorXd activity; };
struct SmoothSettings { Eigen::VectorXd accel_weight; double local_weight=0.; };
void add_velocity_reference(Qp&,const Eigen::VectorXd& weight,const Eigen::VectorXd& reference);
SmoothState smooth_step(const SmoothState&,const Linearize&,const Integrate&,double dt,const SmoothSettings&,const Eigen::VectorXd&activity,const std::optional<Eigen::Vector3d>&root_velocity={},const QpOptions& = {});
}
