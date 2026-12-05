#pragma once
#include "runner.hpp"
namespace htmr::emr {
umr::Value trajectory_sanity(const LocomotionRunner&,const Eigen::MatrixXd&q,double floor_tolerance=1e-3);
}
