#pragma once
#include <Eigen/Core>
#include <vector>
namespace htmr::emr::dexterous {
Eigen::MatrixXd information_smooth(const Eigen::MatrixXd &delta,
    const std::vector<Eigen::MatrixXd> &hessians,
    const std::vector<bool> &polished, const Eigen::VectorXd &prior, double lambda);
}
