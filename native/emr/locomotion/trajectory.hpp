#pragma once
#include "smooth_step.hpp"
#include <vector>
namespace htmr::emr {
struct FrameProgram { Linearize linearize; std::optional<Eigen::Vector3d> root_velocity; std::function<void()> begin_frame; };
struct TrajectoryOptions { int steps=2,converge_max_iters=300;double converge_dt=1./30.,converge_tol=1e-3,dt=1./30.;SmoothSettings smooth;QpOptions qp; };
struct TrajectoryResult { Eigen::MatrixXd q;int initialization_iterations; };
using Activity=std::function<Eigen::VectorXd(const Eigen::VectorXd&,const Eigen::VectorXd&)>;
TrajectoryResult retarget_programs(const std::vector<FrameProgram>&,const State&initial,const Integrate&convergence_integrate,const Integrate&scan_integrate,const TrajectoryOptions&,const Activity& = {});
TrajectoryResult retarget_programs(const std::vector<FrameProgram>&,const State&initial,const Integrate&,const TrajectoryOptions&,const Activity& = {});
}
