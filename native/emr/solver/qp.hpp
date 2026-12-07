#pragma once
#include <elastiqp/elastiqp.hpp>
#include <optional>
namespace htmr::emr {
struct Qp { Eigen::MatrixXd P,A,G; Eigen::VectorXd c,b,h,penalty; };
struct WarmStart { Eigen::VectorXd x,y,z; };
struct QpOptions {
 double eps_abs=1e-5; int max_iter=elastiqp::das::Settings{}.max_iter; bool ruiz=true; double target_kappa=1e-3;
 // DiffIK step/converge opt-in; the full diagnostic solve_qp API is unchanged.
 bool fast=false,fast_reuse=true;
 double fast_ruiz_refresh_ratio=4.;
};
struct PrimalDualResult { Eigen::VectorXd x,y,z; int iters=0,converged=0; };
struct QpResult { elastiqp::Solution tight, relaxed; };
PrimalDualResult solve_qp_primal_dual(const Qp&,const std::optional<WarmStart>& = {},const QpOptions& = {});
// Matches ElastiQP 0.2.1 bindings/jax_ffi.cc: fresh solver per invocation,
// explicit primal/dual warm start, tight solution copied before relaxation.
QpResult solve_qp(const Qp&,const std::optional<WarmStart>& = {},const QpOptions& = {});
}
