#pragma once

#include <Eigen/Core>
#include <vector>

#include "spark/contracts/options.hpp"
#include "spark/contracts/skeleton.hpp"
#include "spark/contracts/trajectory.hpp"
#include "spark/core/robot_spec.hpp"

namespace htmr::spark {

// Analytical vs central-FD Jacobian verification for full KDTO (Eq. 21).
double check_kdto_jacobian_fd(const RobotSpec& robot, const KtoTrajectory& kto,
                              const IdQpTrajectory& id, const FootContactSchedule& contacts,
                              const KdtoOptions& opts = {});

KdtoMetrics evaluate_kdto_metrics(const RobotSpec& robot, const KdtoTrajectory& traj,
                                  const FootContactSchedule& contacts, double solve_seconds = 0.0);

KdtoTrajectory solve_stage2c_kdto(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_ik,
                                  const KtoTrajectory& kto, const IdQpTrajectory& id,
                                  const FootContactSchedule& contacts, const KdtoOptions& opts = {},
                                  StageObserver* observer = nullptr);

}  // namespace htmr::spark
