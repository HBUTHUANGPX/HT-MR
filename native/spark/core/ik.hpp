#pragma once

#include <Eigen/Core>
#include <vector>

#include "spark/contracts/options.hpp"
#include "spark/contracts/trajectory.hpp"
#include "spark/core/human_urdf.hpp"
#include "spark/core/robot_spec.hpp"

namespace htmr::spark {

IkResult solve_stage1_ik(const RobotSpec& robot, const CalibratedReference& ref,
                         const IkOptions& opts = {}, StageObserver* observer = nullptr);

IkMetrics evaluate_kinematic_tracking(const RobotSpec& robot, const CalibratedReference& ref,
                                      const std::vector<Eigen::VectorXd>& q_pin,
                                      double solve_seconds = 0.0);

}  // namespace htmr::spark
