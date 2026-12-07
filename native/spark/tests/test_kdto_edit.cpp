#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "spark/core/edit.hpp"
#include "spark/core/human_urdf.hpp"
#include "spark/core/id_qp.hpp"
#include "spark/core/ik.hpp"
#include "spark/core/kdto.hpp"
#include "spark/core/kto.hpp"
#include "spark/core/robot_spec.hpp"
#include "spark/io/motion_io.hpp"

namespace fs = std::filesystem;

namespace {

void require(bool cond, const std::string& msg) {
  if (!cond) throw std::runtime_error("TEST FAILED: " + msg);
}

class CountingObserver final : public htmr::spark::StageObserver {
 public:
  int stages_started = 0;
  int stages_ended = 0;
  int windows_completed = 0;

  void on_stage_begin(std::string_view /*stage_name*/, std::size_t /*num_frames*/) override {
    ++stages_started;
  }
  void on_window_complete(std::string_view /*stage_name*/, int /*window_index*/,
                          std::size_t /*start_frame*/, std::size_t /*end_frame*/,
                          bool /*converged*/) override {
    ++windows_completed;
  }
  void on_stage_end(std::string_view /*stage_name*/, double /*elapsed_seconds*/) override {
    ++stages_ended;
  }
};

htmr::spark::SkeletonSequence build_self_contained_jump_fixture(const fs::path& repo) {
  using namespace htmr::spark;
  SkeletonSequence base = load_human_sequence(repo / "native/emr/human/fixtures/soma-random.npz");
  const std::size_t T = 54;
  const std::size_t nb = base.bone_names.size();
  base.fps = 30.0;
  base.num_frames = T;
  base.positions.assign(T * nb, Eigen::Vector3d::Zero());
  base.rotations.assign(T * nb, Eigen::Matrix3d::Identity());
  for (std::size_t k = 0; k < T; ++k) {
    double dz = 0.0;
    if (k >= 16 && k < 34) {
      const double u = static_cast<double>(k - 15) / 19.0;
      dz = 0.24 * 4.0 * u * (1.0 - u);
    } else if ((k >= 10 && k < 16) || (k >= 34 && k < 40)) {
      dz = -0.04;
    }
    for (std::size_t b = 0; b < nb; ++b) {
      Eigen::Vector3d p = base.rest_positions[b];
      p.z() -= base.rest_sole_z;
      if (dz > 0.0) {
        p.z() += dz;
      } else if (dz < 0.0 && p.z() > 0.12) {
        p.z() += dz * std::min(1.0, (p.z() - 0.12) / 0.70);
      }
      base.positions[k * nb + b] = p;
      base.rotations[k * nb + b] = base.rest_rotations[b];
    }
  }
  base.floor_z = 0.0;
  base.contacts = detect_foot_contacts(base);
  return base;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace htmr::spark;
  try {
    const fs::path repo = argc > 1 ? fs::path(argv[1]) : fs::current_path();
    std::cout << "[SPARK Stage 2C KDTO + Motion Editing Test] repo=" << repo.string() << "\n";

    const RobotSpec g1 = load_robot_spec("unitree_g1", repo);
    const RobotSpec piplus = load_robot_spec("piplus_40v_0908", repo);

    const char* jump_env = std::getenv("SPARK_TEST_JUMP_BVH");
    SkeletonSequence seq;
    if (jump_env && *jump_env && fs::exists(jump_env)) {
      seq = load_human_sequence(jump_env, {}, 90);
    } else {
      seq = build_self_contained_jump_fixture(repo);
    }
    std::cout << "  Loaded motion (" << seq.format << "): frames=" << seq.num_frames
              << " fps=" << seq.fps << "\n";

    for (const RobotSpec* rob : {&g1, &piplus}) {
      CountingObserver obs;
      const CalibratedReference ref = build_calibrated_reference(seq, *rob, true);
      const IkResult ik = solve_stage1_ik(*rob, ref, {}, &obs);

      {
        std::vector<Eigen::VectorXd> q6(ik.q_pin.begin(), ik.q_pin.begin() + 6);
        FootContactSchedule c6;
        c6.left.assign(seq.contacts.left.begin(), seq.contacts.left.begin() + 6);
        c6.right.assign(seq.contacts.right.begin(), seq.contacts.right.begin() + 6);
        const KtoTrajectory kto6 = solve_stage2a_kto(*rob, q6, c6, seq.fps);
        const IdQpTrajectory id6 = solve_stage2b_id_qp(*rob, kto6, c6);
        const double fd_err = check_kdto_jacobian_fd(*rob, kto6, id6, c6);
        std::cout << "  [" << rob->name << "] KDTO analytical vs FD Jacobian max_err=" << fd_err
                  << "\n";
        require(fd_err < 1e-4, "KDTO analytical Jacobian must match FD on " + rob->name);
      }

      const KtoTrajectory kto = solve_stage2a_kto(*rob, ik.q_pin, seq.contacts, seq.fps, {}, &obs);
      const IdQpTrajectory id = solve_stage2b_id_qp(*rob, kto, seq.contacts, {}, &obs);
      const KdtoTrajectory kdto =
          solve_stage2c_kdto(*rob, ik.q_pin, kto, id, seq.contacts, {}, &obs);

      require(obs.stages_started == 4 && obs.stages_ended == 4 && obs.windows_completed >= 2,
              "StageObserver telemetry hooks must fire cleanly");

      std::cout << "  [" << rob->name << "] KDTO: converged=" << kdto.metrics.all_converged
                << " vel_def=" << kdto.metrics.max_vel_defect
                << " kin_def=" << kdto.metrics.max_kin_defect
                << " eom_res=" << kdto.metrics.max_eom_residual
                << " cwc_viol=" << kdto.metrics.max_cwc_violation
                << " swing_w=" << kdto.metrics.max_swing_wrench
                << " min_foot_z=" << kdto.metrics.min_foot_z_m
                << " slip=" << kdto.metrics.max_stance_slip_mps
                << " tau_viol=" << kdto.metrics.max_torque_violation
                << " tau_ratio=" << kdto.metrics.max_torque_ratio
                << " time=" << kdto.metrics.solve_seconds << "s\n";

      require(kdto.metrics.all_converged, "KDTO must converge on " + rob->name);
      require(kdto.metrics.max_vel_defect < 1e-4, "KDTO velocity integration defect too large");
      require(kdto.metrics.max_kin_defect < 1e-4, "KDTO manifold kinematics defect too large");
      require(kdto.metrics.max_eom_residual < 5e-3, "KDTO full RNEA EoM residual too large");
      require(kdto.metrics.max_cwc_violation < 1e-3, "KDTO 6D CWC violation too large");
      require(kdto.metrics.max_swing_wrench < 1e-8, "KDTO swing wrench must vanish");
      require(kdto.metrics.min_foot_z_m >= -5e-4, "KDTO foot ground penetration violated");
      require(kdto.metrics.max_stance_slip_mps < 2e-3, "KDTO stance slip violated");
      require(kdto.metrics.min_collision_margin_m >= -1e-3, "KDTO self-collision violated");
      require(kdto.metrics.max_pos_limit_violation < 1e-4, "KDTO joint position limit violated");
      require(kdto.metrics.max_vel_limit_violation < 1e-4, "KDTO joint velocity limit violated");
      require(kdto.metrics.max_torque_violation < 5e-3, "KDTO joint torque limit violated");

      const JumpHigherResult jh = edit_jump_higher(*rob, ik.q_pin, seq.contacts, seq.fps, 1.6);
      std::cout << "  [" << rob->name << "] JumpHigher(1.6x): orig_com_z=" << jh.orig_apex_com_z
                << " -> kdto_com_z=" << jh.kdto_apex_com_z
                << " flight_frames=" << jh.orig_flight_frames << "->" << jh.resampled_flight_frames
                << " eom_res=" << jh.kdto.metrics.max_eom_residual << "\n";
      require(jh.resampled_flight_frames > jh.orig_flight_frames,
              "JumpHigher must ballistically lengthen flight frames");
      require(jh.kdto_apex_com_z > jh.orig_apex_com_z + 0.02,
              "JumpHigher KDTO must achieve higher apex CoM");
      require(jh.kdto.metrics.max_eom_residual < 1e-2,
              "JumpHigher KDTO must satisfy full rigid-body EoM");

      const ConnectMotionsResult cm =
          edit_connect_standing(*rob, ik.q_pin, seq.contacts, seq.fps, 10, 10);
      std::cout << "  [" << rob->name << "] ConnectStanding: total_frames=" << cm.kdto.q_pin.size()
                << " raw_vel_jump=" << cm.raw_boundary_vel_jump
                << " eom_res=" << cm.kdto.metrics.max_eom_residual
                << " cwc_viol=" << cm.kdto.metrics.max_cwc_violation << "\n";
      require(cm.kdto.q_pin.size() == seq.num_frames + 20, "ConnectStanding frame count mismatch");
      require(cm.kdto.metrics.max_eom_residual < 1e-2,
              "ConnectStanding KDTO must satisfy full rigid-body EoM");
    }

    std::cout << "[SPARK Stage 2C KDTO + Motion Editing Test] ALL PASSED!\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "ERROR: " << e.what() << "\n";
    return 1;
  }
}
