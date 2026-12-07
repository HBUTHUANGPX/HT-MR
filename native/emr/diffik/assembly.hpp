#pragma once
#include "step.hpp"
namespace htmr::emr {
struct TaskRows { Eigen::MatrixXd J; Eigen::VectorXd desired,weight; };
// Select by original compilation context, never by frame or input values.
// WholeOffline372 requires the pinned XLA profile and exactly 372 constraints.
enum class ViolationCostContext { Standalone, WholeOffline372 };
// Opt-in assembly; preserves constraint buffers and the complete cost formula.
Linearization assemble_fast(const TaskRows&,const Eigen::VectorXd&regularization,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b);
Linearization assemble(const TaskRows&,const Eigen::VectorXd&regularization,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b);
Linearization assemble(const TaskRows&,const Eigen::VectorXd&regularization,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b,ViolationCostContext);
}
