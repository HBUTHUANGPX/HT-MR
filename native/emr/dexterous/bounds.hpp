#pragma once
#include <Eigen/Core>
#include <utility>
#include <optional>
namespace htmr::emr {
std::pair<Eigen::VectorXd,Eigen::VectorXd> feasible_box(const Eigen::VectorXd&lower,const Eigen::VectorXd&upper,const Eigen::VectorXd&previous,bool has_previous,double translation_cap,double joint_cap,double steps=1.,std::optional<double> cap_override={});
std::pair<double,double> dexterous_segment_params(const Eigen::Vector3d&,const Eigen::Vector3d&,const Eigen::Vector3d&,const Eigen::Vector3d&,double eps=1e-12);
}
