#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "spark/contracts/options.hpp"
#include "spark/contracts/skeleton.hpp"
#include "spark/math/cwc.hpp"
#include "spark/math/mesh_aabb.hpp"
#include "spark/math/so3.hpp"

namespace {

void require(bool cond, const char* msg) {
  if (!cond) throw std::runtime_error(std::string("TEST FAILED: ") + msg);
}

}  // namespace

int main() {
  using namespace htmr::spark;

  // 1. Validate Option contracts reject invalid configurations immediately
  {
    IkOptions ik{};
    ik.validate();
    ik.base_damping = -1.0;
    bool rejected = false;
    try {
      ik.validate();
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    require(rejected, "IkOptions must reject negative base_damping");

    KtoOptions kto{};
    kto.validate();
    kto.window_size = 0;
    rejected = false;
    try {
      kto.validate();
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    require(rejected, "KtoOptions must reject zero window_size");

    IdQpOptions id{};
    id.validate();
    KdtoOptions kdto{};
    kdto.validate();
  }

  // 2. Validate pure-Eigen SO(3) / affine / min-jerk utilities
  {
    const Eigen::Matrix3d R_small = rodrigues_rotvec(Eigen::Vector3d(1e-10, -2e-10, 3e-10));
    require(std::abs(R_small.determinant() - 1.0) < 1e-12, "Rodrigues small-angle det == 1");

    const Eigen::Vector3d ypr(0.4, -0.25, 0.6);
    const Eigen::Matrix3d R = (Eigen::AngleAxisd(ypr[0], Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(ypr[1], Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(ypr[2], Eigen::Vector3d::UnitX()))
                                  .toRotationMatrix();
    const Eigen::Vector3d ypr_rec = matrix_to_zyx_euler(R);
    require((ypr - ypr_rec).lpNorm<Eigen::Infinity>() < 1e-12, "ZYX Euler roundtrip exact");

    const Eigen::Vector3d pL(0.02, 0.18, 0.42);
    const Eigen::Vector3d pR(-0.01, 0.15, 0.36);
    const Eigen::Matrix3d A = solve_main_body_affine(pL, pR);
    require((A * pL - pR).norm() < 1e-12, "Main-body affine Eq. 5 exact");

    require(std::abs(min_jerk_alpha(0.0)) < 1e-15 && std::abs(min_jerk_alpha(1.0) - 1.0) < 1e-15 &&
                std::abs(min_jerk_alpha(0.5) - 0.5) < 1e-15,
            "Minimum-jerk boundary conditions");
  }

  // 3. Validate 17-row CWC matrix and zero-allocation inline overload
  {
    const auto C = build_cwc_matrix(0.09, 0.04, 0.7);
    Eigen::Matrix<double, kSpatialWrenchDim, 1> w;
    w << 10.0, -5.0, 200.0, 2.0, -4.0, 1.0;
    require(max_cwc_violation(w, C) == 0.0, "Strictly interior wrench has zero CWC violation");
  }

  // 4. Validate dual-joint (ankle/toe) contact detection & grounded-pivot vs aerial-flight
  {
    SkeletonSequence seq;
    seq.fps = 30.0;
    seq.bone_names = {"pelvis", "left_ankle", "left_foot", "right_ankle", "right_foot"};
    seq.parents = {-1, 0, 1, 0, 3};
    seq.roles.waist = "pelvis";
    seq.roles.left_ankle = "left_ankle";
    seq.roles.left_foot = "left_foot";
    seq.roles.right_ankle = "right_ankle";
    seq.roles.right_foot = "right_foot";
    seq.rest_positions = {
        Eigen::Vector3d(0.0, 0.0, 0.90),    Eigen::Vector3d(0.0, 0.10, 0.07),
        Eigen::Vector3d(0.12, 0.10, 0.02),  Eigen::Vector3d(0.0, -0.10, 0.07),
        Eigen::Vector3d(0.12, -0.10, 0.02),
    };
    seq.rest_rotations.assign(5, Eigen::Matrix3d::Identity());

    constexpr std::size_t kFrames = 15;
    seq.num_frames = kFrames;
    seq.positions.assign(kFrames * 5, Eigen::Vector3d::Zero());
    seq.rotations.assign(kFrames * 5, Eigen::Matrix3d::Identity());
    for (std::size_t k = 0; k < kFrames; ++k) {
      for (std::size_t b = 0; b < 5; ++b) {
        seq.positions[k * 5 + b] = seq.rest_positions[b];
      }
      if (k >= 3 && k <= 6) {
        // Walking push-off on right foot: toe stays planted while ankle rolls forward at 0.75 m/s;
        // left leg swings high in the air.
        const double dt = 1.0 / seq.fps;
        seq.positions[k * 5 + 1].z() = 0.25;
        seq.positions[k * 5 + 2].z() = 0.20;
        seq.positions[k * 5 + 3].x() += 0.75 * static_cast<double>(k - 2) * dt;
        seq.positions[k * 5 + 3].z() = 0.11;
      } else if (k >= 7 && k <= 9) {
        // Grounded spin on right foot: right foot remains at floor z=0.02 while pivoting at 0.85
        // m/s; left leg kicks to z=0.40 m -> must NOT be misclassified as aerial flight!
        const double dt = 1.0 / seq.fps;
        seq.positions[k * 5 + 1].z() = 0.45;
        seq.positions[k * 5 + 2].z() = 0.40;
        seq.positions[k * 5 + 3].y() += 0.85 * static_cast<double>(k - 6) * dt;
        seq.positions[k * 5 + 4].y() += 0.85 * static_cast<double>(k - 6) * dt;
      } else if (k >= 11 && k <= 13) {
        // True aerial jump: both feet lifted +0.22 m clear of floor -> both must be Swing.
        for (std::size_t b = 0; b < 5; ++b) {
          seq.positions[k * 5 + b].z() += 0.22;
        }
      }
    }

    const FootContactSchedule sched = detect_foot_contacts(seq);
    for (std::size_t k = 3; k <= 6; ++k) {
      require(sched.right[k] != ContactPhase::Swing,
              "Stationary toe during walking push-off must maintain right-foot contact");
    }
    for (std::size_t k = 7; k <= 9; ++k) {
      require(sched.right[k] == ContactPhase::FirstContact && sched.left[k] == ContactPhase::Swing,
              "Grounded single-foot spin must keep flat CWC support without false aerial flight");
    }
    for (std::size_t k = 11; k <= 13; ++k) {
      require(sched.left[k] == ContactPhase::Swing && sched.right[k] == ContactPhase::Swing,
              "True aerial jump with both feet lifted must preserve double-swing flight phase");
    }
  }

  std::cout << "[SPARK Contracts & Math Standalone Test] ALL PASSED!\n";
  return 0;
}
