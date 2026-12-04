#pragma once
#include "assembly.hpp"
#include <vector>
#include <optional>
namespace htmr::emr {
struct FootPoint { double z; int foot; Eigen::MatrixXd jacobian; };
struct NoSlipOptions { double weight=1,sigma=.01,plant_weight=0,plant_gain=30,plant_margin=0; std::optional<double> plant_sigma; };
TaskRows no_slip(const std::vector<FootPoint>&,const Eigen::VectorXd&contact,const NoSlipOptions&);
}
