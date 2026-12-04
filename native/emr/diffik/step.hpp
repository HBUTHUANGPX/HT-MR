#pragma once
#include "qp.hpp"
#include <functional>
namespace htmr::emr {
struct Linearization { Qp qp; double cost; };
struct State { Eigen::VectorXd q; WarmStart warm; };
struct StepResult { State state; Eigen::VectorXd velocity; int qp_iters; bool converged; double cost; };
using Linearize=std::function<Linearization(const Eigen::VectorXd&)>;
using Integrate=std::function<Eigen::VectorXd(const Eigen::VectorXd&,const Eigen::VectorXd&,double)>;
StepResult step(const State&,const Linearize&,const Integrate&,double,const QpOptions& = {});
struct Convergence { State state; int iterations; };
Convergence converge(const State&,const Linearize&,const Integrate&,int,double,double,const QpOptions& = {});
Eigen::VectorXd integrate_quaternion_base(const Eigen::VectorXd&,const Eigen::VectorXd&,double);
}
