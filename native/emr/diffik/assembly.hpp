#pragma once
#include "step.hpp"
namespace htmr::emr {
struct TaskRows { Eigen::MatrixXd J; Eigen::VectorXd desired,weight; };
Linearization assemble(const TaskRows&,const Eigen::VectorXd&regularization,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b);
}
