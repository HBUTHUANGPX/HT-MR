#pragma once
#include <Eigen/Core>
namespace htmr::emr::hoi {
// Original scipy gaussian_filter1d(axis=0,mode="nearest",truncate=4).
Eigen::MatrixXd numpy_gaussian_filter(const Eigen::MatrixXd&,double sigma);
}
