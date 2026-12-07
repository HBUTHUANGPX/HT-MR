#include "spark/math/so3.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace htmr::spark {

Eigen::Matrix3d rodrigues_rotvec(const Eigen::Vector3d& v) {
  constexpr double kSmallAngleTol = 1e-8;
  const double angle = v.norm();
  if (angle <= kSmallAngleTol) {
    Eigen::Matrix3d K;
    K << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return Eigen::Matrix3d::Identity() + K + 0.5 * (K * K);
  }
  const Eigen::Vector3d axis = v / angle;
  return Eigen::AngleAxisd(angle, axis).toRotationMatrix();
}

Eigen::Vector3d matrix_to_zyx_euler(const Eigen::Matrix3d& R) {
  constexpr double kGimbalLockTol = 1e-8;
  const double sy = std::clamp(-R(2, 0), -1.0, 1.0);
  const double pitch = std::asin(sy);
  const double cy = std::sqrt(std::max(0.0, R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0)));
  double roll = 0.0;
  double yaw = 0.0;
  if (cy > kGimbalLockTol) {
    roll = std::atan2(R(2, 1), R(2, 2));
    yaw = std::atan2(R(1, 0), R(0, 0));
  } else {
    roll = std::atan2(-R(1, 2), R(1, 1));
    yaw = 0.0;
  }
  return Eigen::Vector3d(yaw, pitch, roll);
}

Eigen::Matrix3d solve_main_body_affine(const Eigen::Vector3d& p_L, const Eigen::Vector3d& p_R) {
  constexpr double kMinAxisSpanM = 1e-3;
  Eigen::Matrix3d A = Eigen::Matrix3d::Identity();
  const double sy = std::abs(p_L.y()) > kMinAxisSpanM ? (p_R.y() / p_L.y()) : 1.0;
  const double sz = std::abs(p_L.z()) > kMinAxisSpanM ? (p_R.z() / p_L.z()) : 1.0;
  const double kx = std::abs(p_L.z()) > kMinAxisSpanM ? ((p_R.x() - p_L.x()) / p_L.z()) : 0.0;
  A(0, 2) = kx;
  A(1, 1) = sy;
  A(2, 2) = sz;
  return A;
}

Eigen::Matrix3d flat_yaw_rotation(const Eigen::Matrix3d& R) {
  const double yaw = std::atan2(R(1, 0), R(0, 0));
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

double min_jerk_alpha(double s) {
  const double u = std::clamp(s, 0.0, 1.0);
  return u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
}

}  // namespace htmr::spark
