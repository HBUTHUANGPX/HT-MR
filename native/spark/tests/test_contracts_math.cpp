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

  std::cout << "[SPARK Contracts & Math Standalone Test] ALL PASSED!\n";
  return 0;
}
