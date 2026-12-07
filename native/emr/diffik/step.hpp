#pragma once
#include "qp.hpp"
#include <functional>
namespace htmr::emr {
struct Linearization { Qp qp; double cost; };
struct State { Eigen::VectorXd q; WarmStart warm; };
struct StepResult { State state; Eigen::VectorXd velocity; int qp_iters; bool converged; double cost; };
using Linearize=std::function<Linearization(const Eigen::VectorXd&)>;
using Integrate=std::function<Eigen::VectorXd(const Eigen::VectorXd&,const Eigen::VectorXd&,double)>;
// The runtime check itself uses the baseline ISA. FAST requires AVX2 and FMA.
bool fast_solver_available() noexcept;
// Trajectory entry only, on the solving thread; never reset between substeps.
void reset_fast_solver();
StepResult step(const State&,const Linearize&,const Integrate&,double,const QpOptions& = {});
struct Convergence { State state; int iterations; };
Convergence converge(const State&,const Linearize&,const Integrate&,int,double,double,const QpOptions& = {});
Eigen::VectorXd integrate_quaternion_base(const Eigen::VectorXd&,const Eigen::VectorXd&,double);
// Stored q and the separately fused FK consumer use different normalization
// graphs in the pinned whole-Offline initialization. Quaternion order is wxyz.
struct QuaternionIntegration { Eigen::VectorXd q; Eigen::Vector4d fk_quaternion; };
QuaternionIntegration integrate_quaternion_base_context(const Eigen::VectorXd&,const Eigen::VectorXd&,double);
QuaternionIntegration integrate_quaternion_base_scan_context(const Eigen::VectorXd&,const Eigen::VectorXd&,double);
}
