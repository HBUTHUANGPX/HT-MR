#include "edit.hpp"
#include "human_urdf.hpp"
#include "id_qp.hpp"
#include "ik.hpp"
#include "kdto.hpp"
#include "kto.hpp"
#include "motion_io.hpp"
#include "robot_spec.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace htmr::spark;

namespace {
void require(bool cond, const std::string& msg) {
  if (!cond) throw std::runtime_error("TEST FAILED: " + msg);
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const fs::path repo = argc > 1 ? fs::path(argv[1]) : fs::current_path();
    std::cout << "[SPARK Stage 2C KDTO + Motion Editing Test] repo=" << repo.string() << "\n";

    const RobotSpec g1 = load_robot_spec("unitree_g1", repo);
    const RobotSpec piplus = load_robot_spec("piplus_40v_0908", repo);

    const fs::path soma_jump =
        "/Users/huangpeixin/HPXLoco_ht/soma-retargeter/assets/motions/bvh/high_jump_R_001__A277.bvh";
    const fs::path jump_bvh =
        "/Users/huangpeixin/HPXLoco_ht/datasets/lafan1/raw/jumps1_subject1.bvh";
    const fs::path dance_npz = repo / "sample_data/lafan1_smplx/dance1_subject2.npz";
    const fs::path smplx_dir = "/Users/huangpeixin/HPXLoco_ht/UMR/smpl";

    SkeletonSequence seq;
    if (fs::exists(soma_jump)) {
      seq = load_human_sequence(soma_jump, {}, 90);
    } else if (fs::exists(jump_bvh)) {
      const auto full_jump = load_human_sequence(jump_bvh, {}, 150);
      seq = full_jump.slice(45, 45);
    } else {
      seq = load_human_sequence(dance_npz, smplx_dir, 45);
    }
    std::cout << "  Loaded motion (" << seq.format << "): frames=" << seq.num_frames
              << " fps=" << seq.fps << "\n";

    for (const RobotSpec* rob : {&g1, &piplus}) {
      const CalibratedReference ref = build_calibrated_reference(seq, *rob, true);
      const IkResult ik = solve_stage1_ik(*rob, ref);

      // 1. Analytical vs FD Jacobian check for FULL KDTO (RNEA + CWC + contact + collision!)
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

      // 2. Full progressive KTO -> ID QP -> KDTO
      const KtoTrajectory kto = solve_stage2a_kto(*rob, ik.q_pin, seq.contacts, seq.fps);
      const IdQpTrajectory id = solve_stage2b_id_qp(*rob, kto, seq.contacts);
      const KdtoTrajectory kdto =
          solve_stage2c_kdto(*rob, ik.q_pin, kto, id, seq.contacts);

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

      // 3. Motion Editing (Sec. V-B): Jump Higher & Connect Standing
      const JumpHigherResult jh =
          edit_jump_higher(*rob, ik.q_pin, seq.contacts, seq.fps, 1.6);
      std::cout << "  [" << rob->name << "] JumpHigher(1.6x): orig_com_z=" << jh.orig_apex_com_z
                << " -> kdto_com_z=" << jh.kdto_apex_com_z << " flight_frames="
                << jh.orig_flight_frames << "->" << jh.resampled_flight_frames
                << " eom_res=" << jh.kdto.metrics.max_eom_residual << "\n";
      require(jh.resampled_flight_frames > jh.orig_flight_frames,
              "JumpHigher must ballistically lengthen flight frames");
      require(jh.kdto_apex_com_z > jh.orig_apex_com_z + 0.02,
              "JumpHigher KDTO must achieve higher apex CoM");
      require(jh.kdto.metrics.max_eom_residual < 1e-2,
              "JumpHigher KDTO must satisfy full rigid-body EoM");

      const ConnectMotionsResult cm =
          edit_connect_standing(*rob, ik.q_pin, seq.contacts, seq.fps, 10, 10);
      std::cout << "  [" << rob->name << "] ConnectStanding: total_frames="
                << cm.kdto.q_pin.size() << " raw_vel_jump=" << cm.raw_boundary_vel_jump
                << " eom_res=" << cm.kdto.metrics.max_eom_residual
                << " cwc_viol=" << cm.kdto.metrics.max_cwc_violation << "\n";
      require(cm.kdto.q_pin.size() == seq.num_frames + 20,
              "ConnectStanding frame count mismatch");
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
