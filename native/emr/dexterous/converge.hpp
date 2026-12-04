#pragma once
#include "qp.hpp"
#include <functional>
#include <array>
namespace htmr::emr {
// Model callbacks retain ownership of exact contact selection and analytic rows.
// This controller alone is not a complete dexterous retargeter.
struct DexterousEvaluation {
 double merit=0., internal_cost=0., total=0., violation=0.;
 Eigen::VectorXi selected;
};
struct DexterousLinearization {
 Eigen::MatrixXd Q,G;
 Eigen::VectorXd c,h,upper,lower;
};
struct DexterousConvergeOptions {
 double radius=.5,shrink=.25,minimum_radius=1./256.,tol=1e-4,stop_relative=1e-3,cost_scale=1.;
 Eigen::VectorXd trust_scale,penalty;
 QpOptions qp;
};
struct DexterousProgram {
 std::function<DexterousEvaluation(const Eigen::VectorXd&,std::optional<double>)> evaluate;
 std::function<DexterousLinearization(const Eigen::VectorXd&,const DexterousEvaluation&)> linearize;
 std::function<Eigen::VectorXd(const Eigen::VectorXd&,const Eigen::VectorXd&)> integrate_project;
};
struct DexterousConvergeResult {
 Eigen::VectorXd x;
 int iterations=0,accepted=0;
 DexterousEvaluation evaluation;
 WarmStart warm;
 int encoded_iterations() const {return iterations+1000*accepted;}
};
DexterousConvergeResult dexterous_converge(const DexterousProgram&,const Eigen::VectorXd&,
 int max_iterations,const DexterousConvergeOptions&,const std::optional<WarmStart>& = {});
}
namespace htmr::emr {
struct DexterousRescueResult {DexterousConvergeResult result;bool rescued=false;};
// Cold start each attempt; both rescues are triggered by the FIRST result's
// hard violation, even if the previous-pose rescue becomes feasible.
DexterousRescueResult dexterous_rescue(const std::array<Eigen::VectorXd,3>&,
 const std::function<DexterousConvergeResult(const Eigen::VectorXd&)>&);
}
