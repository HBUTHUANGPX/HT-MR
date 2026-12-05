#pragma once
#include <Eigen/Core>
#include <vector>
namespace htmr::emr::hand_numpy {
double acos(double);
double asin(double);
Eigen::Matrix3d inverse3(const Eigen::Matrix3d &);
Eigen::Matrix3d matmul3(const Eigen::Matrix3d &, const Eigen::Matrix3d &);
Eigen::MatrixXd matmul(const Eigen::MatrixXd &, const Eigen::MatrixXd &);
Eigen::VectorXd least_squares(const Eigen::MatrixXd &, const Eigen::VectorXd &);
std::vector<size_t> argsort(const std::vector<double> &);
} // namespace htmr::emr::hand_numpy
