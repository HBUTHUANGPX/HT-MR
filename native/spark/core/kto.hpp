#pragma once

#include <Eigen/Core>
#include <vector>

#include "spark/contracts/options.hpp"
#include "spark/contracts/skeleton.hpp"
#include "spark/contracts/trajectory.hpp"
#include "spark/core/robot_spec.hpp"

namespace htmr::spark {

// Finite-difference check helper for KTO window constraint Jacobian (used by tests).
double check_kto_jacobian_fd(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_ref,
                             const FootContactSchedule& contacts, double fps,
                             const KtoOptions& opts = {});

KtoMetrics evaluate_kto_metrics(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_pin,
                                const std::vector<Eigen::VectorXd>& v,
                                const FootContactSchedule& contacts, double fps,
                                double solve_seconds = 0.0);

KtoTrajectory solve_stage2a_kto(const RobotSpec& robot, const std::vector<Eigen::VectorXd>& q_ik,
                                const FootContactSchedule& contacts, double fps,
                                const KtoOptions& opts = {}, StageObserver* observer = nullptr);

}  // namespace htmr::spark
