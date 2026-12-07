#pragma once

#include "spark/contracts/options.hpp"
#include "spark/contracts/skeleton.hpp"
#include "spark/contracts/trajectory.hpp"
#include "spark/core/robot_spec.hpp"

namespace htmr::spark {

IdQpTrajectory solve_stage2b_id_qp(const RobotSpec& robot, const KtoTrajectory& kto,
                                   const FootContactSchedule& contacts,
                                   const IdQpOptions& opts = {}, StageObserver* observer = nullptr);

}  // namespace htmr::spark
