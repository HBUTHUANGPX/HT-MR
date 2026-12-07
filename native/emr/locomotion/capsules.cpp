#include "emr/profiling.hpp"
#include "capsules.hpp"
#include "geometry.hpp"
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace htmr::emr {
namespace detail {
std::array<double,32> whole_offline_capsule_lengths32(
    const SelectedCapsulePoints32& pa, const SelectedCapsulePoints32& pb) {
#if defined(__linux__) && defined(__x86_64__)
  std::array<double,32> lengths;
  for (std::size_t i = 0; i < lengths.size(); ++i) {
    const Eigen::Vector3d d = pb[i] - pa[i];
    // Frozen maximum_sqrt_fusion{,.5,.2,.1}: no contraction/reassociation.
    // Build with -ffp-contract=off -fno-fast-math, as for the other XLA kernels.
    const double norm2 = (d[0]*d[0] + d[1]*d[1]) + d[2]*d[2];
    lengths[i] = std::sqrt(std::max(norm2, 1e-18));
  }
  return lengths;
#else
  throw std::invalid_argument("whole-Offline capsule context requires Linux x86_64");
#endif
}
}
Eigen::VectorXd capsule_clearances(const RobotKinematics& r,const RobotPose& pose,const std::vector<Capsule>& caps,const std::vector<CapsulePair>& pairs,bool whole_activity) {
  if (caps.empty() || pairs.empty()) throw std::invalid_argument("capsules and pairs required");
  thread_local std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> ends;ends.clear();
  ends.reserve(caps.size());
  for (const auto& c : caps) {
    const auto T = r.frame(pose, c.link_id>=0?c.link_id:r.link_id(c.link));
#if defined(__linux__) && defined(__x86_64__)
    auto world = [&](const Eigen::Vector3d& local) {
      Eigen::Vector3d out;
      for (int k = 0; k < 3; ++k) {
        double value = 0.;
        for (int a = 0; a < 3; ++a) value = std::fma(T(k, a), local[a], value);
        out[k] = T(k, 3) + value;
      }
      return out;
    };
    ends.emplace_back(world(c.p0), world(c.p1));
#else
    ends.emplace_back(T.topRightCorner<3, 1>() + T.topLeftCorner<3, 3>() * c.p0,
                      T.topRightCorner<3, 1>() + T.topLeftCorner<3, 3>() * c.p1);
#endif
  }
  // The pinned LLVM loop vectorizer skips short batches with a remainder
  // (trip count < 16). Complete four-pair batches vectorize even below 16.
  const std::size_t vector_pairs = (pairs.size() % 4 == 0 || pairs.size() >= 16)
                                      ? (pairs.size() / 4) * 4 : 0;
  Eigen::VectorXd out(pairs.size());
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const auto p = pairs[i];
    const auto points = segment_closest_points(
        ends.at(p.a).first, ends.at(p.a).second, ends.at(p.b).first,
        ends.at(p.b).second, 1e-12, !whole_activity && i < vector_pairs);
    const Eigen::Vector3d delta = points.second - points.first;
#if defined(__linux__) && defined(__x86_64__)
    double norm2 = (delta[0] * delta[0] + delta[1] * delta[1]) + delta[2] * delta[2];
    if (whole_activity || i >= vector_pairs)
      norm2 = std::fma(delta[2], delta[2], std::fma(delta[0], delta[0], delta[1] * delta[1]));
#else
    const double norm2 = delta.squaredNorm();
#endif
    const double distance = std::sqrt(std::max(norm2, 1e-18));
    out[i] = distance - (caps.at(p.a).radius + caps.at(p.b).radius + p.margin);
  }
  return out;
}
CapsuleRows capsule_rows(const RobotKinematics& r, const RobotPose& pose,
                         const std::vector<Capsule>& caps,
                         const std::vector<CapsulePair>& pairs,
                         int max_rows, double gain, double penalty) {
  return capsule_rows(r, pose, caps, pairs, max_rows, gain, penalty,
                      CapsuleNormalContext::Standalone);
}
CapsuleRows capsule_rows(const RobotKinematics& r, const RobotPose& pose,
                         const std::vector<Capsule>& caps,
                         const std::vector<CapsulePair>& pairs,
                         int max_rows, double gain, double penalty,
                         CapsuleNormalContext context) {HTMR_PROFILE_SCOPE("rows.capsules");
  if (context != CapsuleNormalContext::Standalone &&
      context != CapsuleNormalContext::WholeOfflineSelected32)
    throw std::invalid_argument("unknown capsule normal context");
  const bool whole = context == CapsuleNormalContext::WholeOfflineSelected32;
  if (whole && (max_rows != 32 || pairs.size() <= 32))
    throw std::invalid_argument("whole-Offline capsule context requires top_k selection of 32 rows");
#if !defined(__linux__) || !defined(__x86_64__)
  if (whole) throw std::invalid_argument("whole-Offline capsule context requires Linux x86_64");
#endif
  if (caps.empty() || pairs.empty()) throw std::invalid_argument("capsules and pairs required");
  thread_local std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> ends, closest;ends.clear();closest.clear();
  ends.reserve(caps.size());
  closest.reserve(pairs.size());
  for (const auto& c : caps) {
    const auto T = r.frame(pose, c.link_id>=0?c.link_id:r.link_id(c.link));
#if defined(__linux__) && defined(__x86_64__)
    auto world = [&](const Eigen::Vector3d& local) {
      Eigen::Vector3d out;
      for (int k = 0; k < 3; ++k) {
        double value = 0.;
        for (int a = 0; a < 3; ++a) value = std::fma(T(k, a), local[a], value);
        out[k] = T(k, 3) + value;
      }
      return out;
    };
    ends.emplace_back(world(c.p0), world(c.p1));
#else
    ends.emplace_back(T.topRightCorner<3, 1>() + T.topLeftCorner<3, 3>() * c.p0,
                      T.topRightCorner<3, 1>() + T.topLeftCorner<3, 3>() * c.p1);
#endif
  }
  // The pinned LLVM loop vectorizer skips short batches with a remainder
  // (trip count < 16). Complete four-pair batches vectorize even below 16.
  const std::size_t vector_pairs = (pairs.size() % 4 == 0 || pairs.size() >= 16)
                                      ? (pairs.size() / 4) * 4 : 0;
  const bool select_rows = max_rows >= 0 && max_rows < static_cast<int>(pairs.size());
  CapsuleRows out;
  out.clearance.resize(pairs.size());
  out.selected.resize(pairs.size());
  std::iota(out.selected.begin(), out.selected.end(), 0);
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    const auto p = pairs[i];
    const auto points = segment_closest_points(
        ends.at(p.a).first, ends.at(p.a).second, ends.at(p.b).first,
        ends.at(p.b).second, 1e-12, i < vector_pairs);
    closest.push_back(points);
    const Eigen::Vector3d delta = points.second - points.first;
#if defined(__linux__) && defined(__x86_64__)
    double norm2 = (delta[0] * delta[0] + delta[1] * delta[1]) + delta[2] * delta[2];
    if (i >= vector_pairs)
      norm2 = std::fma(delta[2], delta[2], std::fma(delta[0], delta[0], delta[1] * delta[1]));
#else
    const double norm2 = delta.squaredNorm();
#endif
    const double distance = std::sqrt(std::max(norm2, 1e-18));
    out.clearance[i] = distance - (caps.at(p.a).radius + caps.at(p.b).radius + p.margin);
  }
  if (select_rows) {
    std::stable_sort(out.selected.begin(), out.selected.end(),
                     [&](int a, int b) { return out.clearance[a] < out.clearance[b]; });
    out.selected.resize(max_rows);
  }
  out.rows = {Eigen::MatrixXd(out.selected.size(), r.nv()),
              Eigen::VectorXd(out.selected.size()),
              Eigen::VectorXd::Constant(out.selected.size(), penalty)};
  std::array<double,32> whole_lengths{};
  if (whole) {
    detail::SelectedCapsulePoints32 pa, pb;
    for (std::size_t row = 0; row < 32; ++row) {
      pa[row] = closest[out.selected[row]].first;
      pb[row] = closest[out.selected[row]].second;
    }
    whole_lengths = detail::whole_offline_capsule_lengths32(pa, pb);
  }
  for (std::size_t row = 0; row < out.selected.size(); ++row) {
    const int i = out.selected[row];
    const auto pair = pairs[i];
    // Without top_k, XLA fuses closest points into the difference/Jacobian
    // kernels: all coordinates contract, and h reuses the normal length.
    const auto [pa, pb] = select_rows ? closest[i] : segment_closest_points(
        ends.at(pair.a).first, ends.at(pair.a).second,
        ends.at(pair.b).first, ends.at(pair.b).second);
    const Eigen::Vector3d diff = pb - pa;
#if defined(__linux__) && defined(__x86_64__)
    const double norm2 = std::fma(diff[2], diff[2], std::fma(diff[0], diff[0], diff[1] * diff[1]));
#else
    const double norm2 = diff.squaredNorm();
#endif
    const Eigen::Vector3d n = diff / (whole ? whole_lengths[row]
                                         : std::sqrt(std::max(norm2, 1e-18)));
    auto point_jac = [&](int index, const Eigen::Vector3d& point) {
      const auto& c = caps[index];
      const auto T = r.frame(pose, c.link_id>=0?c.link_id:r.link_id(c.link));
      const Eigen::Vector3d offset = point - T.topRightCorner<3, 1>();
      const auto origin = r.jacobian(pose, c.link_id>=0?c.link_id:r.link_id(c.link));
      Eigen::MatrixXd J = origin.topRows(3);
      for (int col = 0; col < J.cols(); ++col) {
        const Eigen::Vector3d angular = origin.block<3, 1>(3, col);
#if defined(__linux__) && defined(__x86_64__)
        for (int k = 0; k < 3; ++k) {
          const int a = (k + 1) % 3, b = (k + 2) % 3;
          J(k, col) += std::fma(angular[a], offset[b], -angular[b] * offset[a]);
        }
#else
        J.col(col) += angular.cross(offset);
#endif
      }
      return J;
    };
#if defined(__linux__) && defined(__x86_64__)
    const Eigen::MatrixXd difference = point_jac(pair.b, pb) - point_jac(pair.a, pa);
    for (int col = 0; col < r.nv(); ++col) {
      // Elemental dot's vector columns start with FMA(+0), scalar remainder
      // with multiplication. A single row uses a fused reduction with +0.
      double value = (out.selected.size() == 1 || col < (r.nv() / 4) * 4)
                         ? std::fma(n[0], difference(0, col), 0.)
                         : n[0] * difference(0, col);
      for (int k = 1; k < 3; ++k) value = std::fma(n[k], difference(k, col), value);
      out.rows.G(row, col) = -value;
    }
    out.rows.h[row] = gain * (select_rows ? out.clearance[i]
        : std::sqrt(std::max(norm2, 1e-18)) - (caps[pair.a].radius + caps[pair.b].radius + pair.margin));
#else
    out.rows.G.row(row) = -n.transpose() * (point_jac(pair.b, pb) - point_jac(pair.a, pa));
    out.rows.h[row] = gain * out.clearance[i];
#endif
  }
  return out;
}
} // namespace htmr::emr
