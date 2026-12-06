#pragma once
#include "id_qp.hpp"
#include "kdto.hpp"
#include "kto.hpp"
#include "robot_spec.hpp"
#include <Eigen/Core>
#include <cstddef>
#include <vector>

namespace htmr::spark {

struct JumpHigherResult {
  double scale_requested = 1.5;
  double orig_apex_com_z = 0.0;
  double edited_ref_apex_com_z = 0.0;
  double kdto_apex_com_z = 0.0;
  double com_excursion_ratio = 1.0;
  std::size_t orig_flight_frames = 0;
  std::size_t resampled_flight_frames = 0;

  std::vector<Eigen::VectorXd> q_edited_ref;
  FootContactSchedule edited_contacts;
  KtoTrajectory kto;
  IdQpTrajectory id;
  KdtoTrajectory kdto;
};

struct ConnectMotionsResult {
  std::size_t prepend_stand_frames = 15;
  std::size_t append_stand_frames = 15;
  double raw_boundary_vel_jump = 0.0;
  double kdto_max_acc = 0.0;

  std::vector<Eigen::VectorXd> q_spliced_ref;
  FootContactSchedule spliced_contacts;
  KtoTrajectory kto;
  IdQpTrajectory id;
  KdtoTrajectory kdto;
};

// SPARK Sec. V-B (1): Scale aerial jump height by height_scale (>1.0), resample
// flight frames by sqrt(alpha_CoM) at fixed dt, and optimize via KTO -> ID -> KDTO.
JumpHigherResult edit_jump_higher(const RobotSpec& robot,
                                  const std::vector<Eigen::VectorXd>& q_ik,
                                  const FootContactSchedule& contacts,
                                  double fps,
                                  double height_scale = 1.6,
                                  const KtoOptions& kto_opts = {},
                                  const IdQpOptions& id_opts = {},
                                  const KdtoOptions& kdto_opts = {});

// SPARK Sec. V-B (2): Prepend/append static standing segments to a dynamic motion
// and resolve velocity/torque discontinuities via KTO -> ID -> KDTO.
ConnectMotionsResult edit_connect_standing(const RobotSpec& robot,
                                           const std::vector<Eigen::VectorXd>& q_ik,
                                           const FootContactSchedule& contacts,
                                           double fps,
                                           std::size_t prepend_frames = 15,
                                           std::size_t append_frames = 15,
                                           const KtoOptions& kto_opts = {},
                                           const IdQpOptions& id_opts = {},
                                           const KdtoOptions& kdto_opts = {});

}  // namespace htmr::spark
