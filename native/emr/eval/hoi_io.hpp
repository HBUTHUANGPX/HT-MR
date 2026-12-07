#pragma once
#include "emr/hoi/hoi_result.hpp"
namespace htmr::emr::eval::hoi_eval {
hoi::HoiResult load_hoi_result(std::filesystem::path);
Eigen::MatrixXd result_matrix(const umr::Array &);
} // namespace htmr::emr::eval::hoi_eval
