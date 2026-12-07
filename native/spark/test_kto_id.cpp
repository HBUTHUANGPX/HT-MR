#include "cwc.hpp"
#include "human_urdf.hpp"
#include "id_qp.hpp"
#include "ik.hpp"
#include "kto.hpp"
#include "motion_io.hpp"
#include "robot_spec.hpp"
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace htmr::spark;

namespace {
void require(bool cond, const std::string& msg) {
  if (!cond) throw std::runtime_error("TEST FAILED: " + msg);
}

SkeletonSequence build_self_contained_jump_fixture(const fs::path& repo) {
  SkeletonSequence base =
      load_human_sequence(repo / "native/emr/human/fixtures/soma-random.npz");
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
      dz = 0.24 * 4.0 * u * (1.0 - u);  // smooth 24 cm ballistic jump
    } else if ((k >= 10 && k < 16) || (k >= 34 && k < 40)) {
      dz = -0.04;  // crouch before takeoff / after landing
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
  try {
    const fs::path repo = argc > 1 ? fs::path(argv[1]) : fs::current_path();
    std::cout << "[SPARK Stage 2A KTO + 2B ID Test] repo=" << repo.string() << "\n";

    // 1. Verify 17-row CWC algebra (Caron-Pham-Nakamura, Eq. 17-18)
    {
      const double X = 0.10, Y = 0.04, mu = 0.7;
      // Saturated corner force at (+X, +Y, 0): f = (mu*fz, mu*fz, fz), tau = p x f
      const double fz = 300.0;
      Eigen::Matrix<double, 6, 1> w_corner;
      w_corner << mu * fz, mu * fz, fz, Y * fz, -X * fz, mu * (X - Y) * fz;
      require(max_cwc_violation(w_corner, X, Y, mu) < 1e-11,
              "Saturated corner wrench must lie inside exact CWC");

      Eigen::Matrix<double, 6, 1> w_pull = w_corner;
      w_pull[2] = -1.0;
      require(max_cwc_violation(w_pull, X, Y, mu) > 0.5,
              "Pulling normal force must violate CWC");

      Eigen::Matrix<double, 6, 1> w_tip;
      w_tip << 0.0, 0.0, fz, 0.0, 1.2 * X * fz, 0.0;
      require(max_cwc_violation(w_tip, X, Y, mu) > 1.0,
              "CoP outside foot length X must violate CWC");
    }

    const RobotSpec g1 = load_robot_spec("unitree_g1", repo);
    const RobotSpec piplus = load_robot_spec("piplus_40v_0908", repo);

    const fs::path dance_npz = repo / "sample_data/lafan1_smplx/dance1_subject2.npz";
    const char* jump_env = std::getenv("SPARK_TEST_JUMP_BVH");

    SkeletonSequence seq;
    if (jump_env && *jump_env && fs::exists(jump_env)) {
      seq = load_human_sequence(jump_env, {}, 80);
    } else if (fs::exists(dance_npz) && has_smplx_model()) {
      seq = load_human_sequence(dance_npz, {}, 80);
    } else {
      seq = build_self_contained_jump_fixture(repo);
    }
    std::cout << "  Loaded motion: frames=" << seq.num_frames << " fps=" << seq.fps << "\n";

    for (const RobotSpec* rob : {&g1, &piplus}) {
      const CalibratedReference ref = build_calibrated_reference(seq, *rob, true);
      const IkResult ik = solve_stage1_ik(*rob, ref);

      // 2. Analytical vs Central-FD Jacobian test on 8-frame slice
      {
        std::vector<Eigen::VectorXd> q_short(ik.q_pin.begin(), ik.q_pin.begin() + 8);
        FootContactSchedule c_short;
        c_short.left.assign(seq.contacts.left.begin(), seq.contacts.left.begin() + 8);
        c_short.right.assign(seq.contacts.right.begin(), seq.contacts.right.begin() + 8);
        const double fd_err = check_kto_jacobian_fd(*rob, q_short, c_short, seq.fps);
        std::cout << "  [" << rob->name << "] KTO analytical vs FD Jacobian max_err=" << fd_err
                  << "\n";
        require(fd_err < 5e-5, "KTO analytical Jacobian must match FD on " + rob->name);
      }

      // 3. Run Stage 2A KTO + Stage 2B ID QP
      const KtoTrajectory kto = solve_stage2a_kto(*rob, ik.q_pin, seq.contacts, seq.fps);
      const IdQpTrajectory id = solve_stage2b_id_qp(*rob, kto, seq.contacts);

      std::cout << "  [" << rob->name << "] KTO: converged=" << kto.metrics.all_converged
                << " kin_def=" << kto.metrics.max_kin_defect
                << " min_foot_z=" << kto.metrics.min_foot_z_m
                << " max_stance_v=" << kto.metrics.max_stance_vel_mps
                << " min_col_margin=" << kto.metrics.min_collision_margin_m
                << " time=" << kto.metrics.solve_seconds << "s\n";

      std::cout << "  [" << rob->name << "] ID QP: frames=" << id.metrics.solved_frames << "/"
                << seq.num_frames << " eom_res=" << id.metrics.max_eom_residual
                << " cwc_viol=" << id.metrics.max_cwc_violation
                << " swing_w=" << id.metrics.max_swing_wrench
                << " tau_viol=" << id.metrics.max_torque_violation
                << " tau_ratio=" << id.metrics.max_torque_ratio
                << " rms_stance_acc=" << id.metrics.rms_stance_acc
                << " time=" << id.metrics.solve_seconds << "s\n";

      require(kto.metrics.all_converged, "KTO must converge on " + rob->name);
      require(kto.metrics.max_kin_defect < 1e-3, "KTO kinematics defect too large");
      require(kto.metrics.min_foot_z_m >= -5e-3, "KTO ground penetration violated");
      require(kto.metrics.max_stance_vel_mps < 2e-3, "KTO stance foot slip violated");
      require(kto.metrics.min_collision_margin_m >= -1e-3, "KTO self-collision violated");
      require(kto.metrics.max_pos_limit_violation < 1e-4, "KTO joint position bound violated");
      require(kto.metrics.max_vel_limit_violation < 1e-4, "KTO joint velocity bound violated");

      require(static_cast<std::size_t>(id.metrics.solved_frames) == seq.num_frames,
              "ID QP must solve all frames");
      require(id.metrics.max_eom_residual < 1e-8, "ID QP EoM residual must vanish");
      require(id.metrics.max_swing_wrench < 1e-10, "ID QP swing wrench must be zero");
      require(id.metrics.max_cwc_violation < 1e-3, "ID QP CWC violation too large");
      require(id.metrics.max_torque_violation < 1e-3, "ID QP torque limit violation too large");
    }

    std::cout << "[SPARK Stage 2A KTO + 2B ID Test] ALL PASSED!\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "ERROR: " << e.what() << "\n";
    return 1;
  }
}
