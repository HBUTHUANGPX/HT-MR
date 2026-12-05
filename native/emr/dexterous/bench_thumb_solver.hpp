// Analytic thumb-chain Jacobian and bounded trust-region reflective least
// squares. Adapted from EMR thumb_map.py (native/reference/EMR-LICENSE) and
// SciPy _lsq/trf.py/common.py (native/reference/SciPy-LICENSE.txt).
// The trust-region SVD uses the pinned SciPy provider, as scipy.optimize does.
#pragma once
#include "bench_thumb_numeric.hpp"
#include "bench_thumb_random.hpp"
#include "numpy_profile.hpp"
#include "production_geometry.hpp"
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>

namespace htmr::emr::bench_thumb_detail {
using Vec = Eigen::VectorXd;
using Mat = Eigen::MatrixXd;
struct ThumbChain {
  struct Step {
    Eigen::Matrix3d origin;
    Eigen::Vector3d axis;
    int variable = -1;
  };
  std::vector<Step> steps;
  std::array<int, 4> owner{};
  std::array<Eigen::Vector3d, 4> local;
  Vec lower, upper;
  ThumbChain(const HandRobotSpec &spec,
             const HandProductionGeometry &geometry) {
    const auto &g = geometry.solver;
    auto kin = RobotKinematics::from_urdf(spec.urdf.string(), g.joint_names);
    std::unordered_map<std::string, const RobotJoint *> by_child;
    for (const auto &j : kin.joints())
      by_child[j.child] = &j;
    std::vector<const RobotJoint *> path;
    std::string link = spec.fingers[0].segments[2];
    while (by_child.contains(link)) {
      auto j = by_child.at(link);
      path.push_back(j);
      link = j->parent;
    }
    std::reverse(path.begin(), path.end());
    std::map<std::string, int> variable, stop{{kin.root_link(), 0}};
    const auto &names = spec.fingers[0].joints;
    lower.resize(names.size());
    upper.resize(names.size());
    auto lo = kin.lower_limits(), hi = kin.upper_limits();
    for (size_t k = 0; k < names.size(); ++k) {
      variable[names[k]] = k;
      auto it = std::find(g.joint_names.begin(), g.joint_names.end(), names[k]);
      if (it == g.joint_names.end())
        throw std::invalid_argument("thumb joint missing from robot");
      int i = it - g.joint_names.begin();
      lower[k] = double(float(lo[i]));
      upper[k] = double(float(hi[i]));
      if (!std::isfinite(lower[k]) || !std::isfinite(upper[k]) ||
          lower[k] >= upper[k])
        throw std::invalid_argument(
            "thumb fitting requires finite nonempty joint bounds");
    }
    std::vector<bool> seen(names.size());
    for (auto j : path) {
      if (j->is_mimic())
        throw std::invalid_argument("mimic joint on thumb chain");
      Step s;
      s.origin = j->origin.topLeftCorner<3, 3>();
      s.axis = j->axis;
      if (j->type == RobotJoint::Revolute && variable.contains(j->name)) {
        s.variable = variable.at(j->name);
        seen[s.variable] = true;
      }
      steps.push_back(s);
      stop[j->child] = steps.size();
    }
    if (std::find(seen.begin(), seen.end(), false) != seen.end())
      throw std::invalid_argument("thumb joint is not on distal chain");
    for (int k = 0; k < 3; ++k) {
      const auto &name = spec.fingers[0].segments[k];
      if (!stop.contains(name))
        throw std::invalid_argument("thumb segments must lie on one chain");
      owner[k] = stop.at(name);
      bool found = false;
      for (const auto &pad : g.pads)
        if (g.link_names.at(pad.link) == name) {
          local[k] = pad.axis.cast<float>().cast<double>();
          found = true;
          break;
        }
      if (!found)
        throw std::invalid_argument("missing thumb long axis");
    }
    owner[3] = owner[2];
    bool found = false;
    for (const auto &tip : g.tips)
      if (g.link_names.at(tip.link) == spec.fingers[0].segments[2]) {
        local[3] = tip.belly.cast<float>().cast<double>();
        found = true;
        break;
      }
    if (!found)
      throw std::invalid_argument("missing thumb belly axis");
  }
  void evaluate(const Vec &theta, const Eigen::Ref<const Vec> &target,
                Vec &residual, Mat *jac = nullptr) const {
    std::vector<Eigen::Matrix3d> rotations(steps.size() + 1);
    rotations[0] = Eigen::Matrix3d::Identity();
    std::vector<Eigen::Vector3d> axes(theta.size(), Eigen::Vector3d::Zero());
    std::vector<int> axis_step(theta.size());
    for (size_t i = 0; i < steps.size(); ++i) {
      const auto &s = steps[i];
      Eigen::Matrix3d r = hand_numpy::matmul3(rotations[i], s.origin);
      if (s.variable >= 0) {
        axes[s.variable] = thumb_mv(r, s.axis);
        axis_step[s.variable] = i + 1;
        double x = s.axis[0], y = s.axis[1], z = s.axis[2],
               c = std::cos(theta[s.variable]),
               sn = std::sin(theta[s.variable]), C = 1. - c;
        Eigen::Matrix3d q;
        q << c + x * x * C, x * y * C - z * sn, x * z * C + y * sn,
            y * x * C + z * sn, c + y * y * C, y * z * C - x * sn,
            z * x * C - y * sn, z * y * C + x * sn, c + z * z * C;
        r = hand_numpy::matmul3(r, q);
      }
      rotations[i + 1] = r;
    }
    constexpr double weights[]{.5, .7, 1., 1.};
    residual.resize(12);
    if (jac)
      jac->setZero(12, theta.size());
    for (int i = 0; i < 4; ++i) {
      Eigen::Vector3d d = thumb_mv(rotations[owner[i]], local[i]);
      residual.segment<3>(3 * i) = weights[i] * (d - target.segment<3>(3 * i));
      if (jac)
        for (int k = 0; k < theta.size(); ++k)
          if (axis_step[k] <= owner[i])
            jac->block<3, 1>(3 * i, k) = weights[i] * axes[k].cross(d);
    }
  }
};
inline Vec feasible(Vec x, const Vec &lo, const Vec &hi, double margin) {
  for (int k = 0; k < x.size(); ++k) {
    double l = x[k] - lo[k], h = hi[k] - x[k];
    bool lower = l <= std::min(h, margin * std::max(1., std::abs(lo[k])));
    bool upper = h <= std::min(l, margin * std::max(1., std::abs(hi[k])));
    if (upper)
      x[k] = margin ? hi[k] - margin * std::max(1., std::abs(hi[k]))
                    : std::nextafter(hi[k], lo[k]);
    else if (lower)
      x[k] = margin ? lo[k] + margin * std::max(1., std::abs(lo[k]))
                    : std::nextafter(lo[k], hi[k]);
    if (x[k] < lo[k] || x[k] > hi[k])
      x[k] = .5 * (lo[k] + hi[k]);
  }
  return x;
}
inline void scaling(const Vec &x, const Vec &gradient, const Vec &lo,
                    const Vec &hi, Vec &v, Vec &dv) {
  v = Vec::Ones(x.size());
  dv = Vec::Zero(x.size());
  for (int k = 0; k < x.size(); ++k)
    if (gradient[k] < 0) {
      v[k] = hi[k] - x[k];
      dv[k] = -1.;
    } else if (gradient[k] > 0) {
      v[k] = x[k] - lo[k];
      dv[k] = 1.;
    }
}
inline double bound_stride(const Vec &x, const Vec &p, const Vec &lo,
                           const Vec &hi, Vec *hits = nullptr) {
  Vec steps = Vec::Constant(x.size(), std::numeric_limits<double>::infinity());
  for (int k = 0; k < x.size(); ++k)
    if (p[k] != 0)
      steps[k] = std::max((lo[k] - x[k]) / p[k], (hi[k] - x[k]) / p[k]);
  double stride = steps.minCoeff();
  if (hits) {
    hits->setZero(x.size());
    for (int k = 0; k < x.size(); ++k)
      if (steps[k] == stride)
        (*hits)[k] = p[k] > 0 ? 1. : -1.;
  }
  return stride;
}
inline double quadratic(const Mat &J, const Vec &diag, const Vec &g,
                        const Vec &p) {
  return .5 * (thumb_dot(thumb_mv(J, p), thumb_mv(J, p)) +
               thumb_dot((p.array() * diag.array()).matrix(), p)) +
         thumb_dot(g, p);
}
inline std::pair<double, double> line_min(const Mat &J, const Vec &diag,
                                          const Vec &g, const Vec &p,
                                          const Vec &origin, double lo,
                                          double hi) {
  Vec v = thumb_mv(J, p), u = thumb_mv(J, origin);
  double a = .5 * (thumb_dot(v, v) +
                   thumb_dot((p.array() * diag.array()).matrix(), p));
  double b = thumb_dot(g, p) + thumb_dot(u, v) +
             thumb_dot((origin.array() * diag.array()).matrix(), p);
  double c = .5 * thumb_dot(u, u) + thumb_dot(g, origin) +
             .5 * thumb_dot((origin.array() * diag.array()).matrix(), origin);
  double t = lo, y = lo * (a * lo + b) + c, other = hi * (a * hi + b) + c;
  if (other < y) {
    t = hi;
    y = other;
  }
  if (a != 0) {
    double extremum = -.5 * b / a;
    if (lo < extremum && extremum < hi) {
      other = extremum * (a * extremum + b) + c;
      if (other < y) {
        t = extremum;
        y = other;
      }
    }
  }
  return {t, y};
}
inline double trust_intersection(const Vec &p, const Vec &r, double delta) {
  double a = thumb_dot(r, r), b = thumb_dot(p, r),
         c = std::min(0., thumb_dot(p, p) - delta * delta);
  if (a == 0)
    return std::numeric_limits<double>::infinity();
  double q = -(b + std::copysign(std::sqrt(b * b - a * c), b));
  if (q == 0)
    return 0.;
  return std::max(q / a, c / q);
}
inline Vec trust_step(const Mat &U, const Vec &s, const Mat &V, const Vec &f,
                      double delta, double &alpha) {
  int n = s.size();
  Vec augmented = Vec::Zero(U.rows());
  augmented.head(f.size()) = f;
  Vec uf = thumb_mv(U.transpose(), augmented, true),
      suf = s.array() * uf.array();
  bool full =
      s[n - 1] > std::numeric_limits<double>::epsilon() * f.size() * s[0];
  if (full) {
    Vec p = -thumb_mv(V, (uf.array() / s.array()).matrix(), true);
    if (thumb_norm(p) <= delta) {
      alpha = 0.;
      return p;
    }
  }
  double upper = thumb_norm(suf) / delta, lower = 0.;
  auto phi = [&](double a) {
    Vec den = s.array().square() + a;
    double norm = thumb_norm((suf.array() / den.array()).matrix());
    Vec terms = suf.array().square() / thumb_cube(den).array();
    // Thumb chains have four/five joints: NumPy sum uses a sequential
    // reduction below eight elements, unlike Eigen's packet reduction.
    double total = 0.;
    for (int k = 0; k < terms.size(); ++k)
      total += terms[k];
    double derivative = -total / norm;
    return std::pair{norm - delta, derivative};
  };
  if (full) {
    auto [p, d] = phi(0.);
    lower = -p / d;
  }
  if (!full && alpha == 0)
    alpha = std::max(.001 * upper, std::sqrt(lower * upper));
  for (int iteration = 0; iteration < 10; ++iteration) {
    if (alpha < lower || alpha > upper)
      alpha = std::max(.001 * upper, std::sqrt(lower * upper));
    auto [p, d] = phi(alpha);
    if (p < 0)
      upper = alpha;
    double ratio = p / d;
    lower = std::max(lower, alpha - ratio);
    alpha -= (p + delta) * ratio / delta;
    if (std::abs(p) < .01 * delta)
      break;
  }
  Vec p =
      -thumb_mv(V, (suf.array() / (s.array().square() + alpha)).matrix(), true);
  double norm = thumb_norm(p);
  if (norm > 0)
    p *= delta / norm;
  return p;
}
struct Selected {
  Vec step, scaled;
  double reduction;
};
inline Selected select_step(const Vec &x, const Mat &J, const Vec &diag,
                            const Vec &g, Vec p, Vec ph, const Vec &d,
                            double delta, const Vec &lo, const Vec &hi,
                            double theta) {
  Vec next = x + p;
  if ((next.array() >= lo.array()).all() && (next.array() <= hi.array()).all())
    return {p, ph, -quadratic(J, diag, g, ph)};
  Vec hits;
  double stride = bound_stride(x, p, lo, hi, &hits);
  Vec rh = ph;
  for (int k = 0; k < rh.size(); ++k)
    if (hits[k] != 0)
      rh[k] *= -1.;
  Vec r = d.array() * rh.array();
  p *= stride;
  ph *= stride;
  Vec on = x + p;
  double tr = trust_intersection(ph, rh, delta),
         bound = bound_stride(on, r, lo, hi), max_stride = std::min(bound, tr);
  double rlo = max_stride > 0 ? (1. - theta) * stride / max_stride : 0.,
         rhi =
             max_stride > 0 ? (max_stride == bound ? theta * bound : tr) : -1.;
  double rvalue = std::numeric_limits<double>::infinity();
  if (rlo <= rhi) {
    auto [t, value] = line_min(J, diag, g, rh, ph, rlo, rhi);
    rh = t * rh + ph;
    r = d.array() * rh.array();
    rvalue = value;
  }
  p *= theta;
  ph *= theta;
  double pvalue = quadratic(J, diag, g, ph);
  Vec agh = -g, ag = d.array() * agh.array();
  double agtr = delta / thumb_norm(agh), agbound = bound_stride(x, ag, lo, hi);
  auto [agt, agvalue] = line_min(J, diag, g, agh, Vec::Zero(x.size()), 0.,
                                 agbound < agtr ? theta * agbound : agtr);
  agh *= agt;
  ag *= agt;
  if (pvalue < rvalue && pvalue < agvalue)
    return {p, ph, -pvalue};
  if (rvalue < pvalue && rvalue < agvalue)
    return {r, rh, -rvalue};
  return {ag, agh, -agvalue};
}
struct Solution {
  Vec theta;
  double cost = std::numeric_limits<double>::infinity();
};
inline Solution bounded_solve(const ThumbChain &chain, const Vec &target,
                              Vec x) {
  x = feasible(x.cwiseMax(chain.lower).cwiseMin(chain.upper), chain.lower,
               chain.upper, 1e-10);
  Vec residual;
  Mat jac;
  chain.evaluate(x, target, residual, &jac);
  int evaluations = 1;
  double cost = .5 * thumb_dot(residual, residual);
  Vec g = thumb_mv(jac.transpose(), residual, true), v, dv;
  scaling(x, g, chain.lower, chain.upper, v, dv);
  double delta = thumb_norm((x.array() / v.array().sqrt()).matrix());
  if (delta == 0)
    delta = 1.;
  double alpha = 0.;
  for (int iteration = 0; iteration < 200 && evaluations < 200; ++iteration) {
    scaling(x, g, chain.lower, chain.upper, v, dv);
    double optimality = (g.array() * v.array()).abs().maxCoeff();
    if (optimality < 1e-12)
      break;
    Vec d = v.array().sqrt(), diag = g.array() * dv.array(),
        gh = d.array() * g.array();
    Mat jh = jac.array().rowwise() * d.transpose().array();
    Mat augmented = Mat::Zero(12 + x.size(), x.size());
    augmented.topRows(12) = jh;
    augmented.bottomRows(x.size()).diagonal() = diag.array().sqrt();
    ThumbSvd svd(augmented);
    bool terminated = false;
    double actual = -1.;
    Vec candidate, new_residual;
    double new_cost = cost;
    while (actual <= 0 && evaluations < 200) {
      Vec ph = trust_step(svd.u, svd.s, svd.v, residual, delta, alpha);
      Vec p = d.array() * ph.array();
      auto selected = select_step(x, jh, diag, gh, p, ph, d, delta, chain.lower,
                                  chain.upper, std::max(.995, 1. - optimality));
      candidate = feasible(x + selected.step, chain.lower, chain.upper, 0.);
      chain.evaluate(candidate, target, new_residual);
      ++evaluations;
      double norm = thumb_norm(selected.scaled);
      new_cost = .5 * thumb_dot(new_residual, new_residual);
      actual = cost - new_cost;
      double ratio = selected.reduction > 0 ? actual / selected.reduction
                     : actual == 0 && selected.reduction == 0 ? 1.
                                                              : 0.;
      double next_delta = ratio < .25                         ? .25 * norm
                          : ratio > .75 && norm > .95 * delta ? 2. * delta
                                                              : delta;
      terminated = (actual < 1e-12 * cost && ratio > .25) ||
                   thumb_norm(selected.step) < 1e-12 * (1e-12 + thumb_norm(x));
      if (terminated)
        break;
      if (next_delta <= 0 || !std::isfinite(next_delta)) {
        terminated = true;
        break;
      }
      alpha *= delta / next_delta;
      delta = next_delta;
    }
    if (actual > 0) {
      x = candidate;
      residual = new_residual;
      cost = new_cost;
      chain.evaluate(x, target, residual, &jac);
      g = thumb_mv(jac.transpose(), residual, true);
    }
    if (terminated)
      break;
  }
  return {x.cwiseMax(chain.lower).cwiseMin(chain.upper), cost};
}
inline Mat solve_clip(const ThumbChain &chain, const Mat &features) {
  std::vector<Vec> starts{
      Vec::Zero(chain.lower.size()).cwiseMax(chain.lower).cwiseMin(chain.upper),
      .5 * (chain.lower + chain.upper)};
  umr::Pcg64 rng{uint64_t(0)};
  for (int i = 2; i < 8; ++i) {
    Vec x(chain.lower.size());
    for (int k = 0; k < x.size(); ++k)
      x[k] = uniform(rng, chain.lower[k], chain.upper[k]);
    starts.push_back(x);
  }
  auto solve_starts = [&](const Vec &target) {
    Solution best{starts[0], std::numeric_limits<double>::infinity()};
    for (const auto &start : starts) {
      auto result = bounded_solve(chain, target, start);
      if (result.cost < best.cost - 1e-15)
        best = std::move(result);
    }
    return best;
  };
  Mat out(features.rows(), chain.lower.size());
  Solution previous;
  for (int t = 0; t < features.rows(); ++t) {
    Vec target = features.row(t).transpose();
    Solution solution;
    if (t == 0)
      solution = solve_starts(target);
    else {
      solution = bounded_solve(chain, target, previous.theta);
      if (solution.cost > previous.cost + .02) {
        auto extra = solve_starts(target);
        if (extra.cost < solution.cost)
          solution = std::move(extra);
      }
    }
    out.row(t) = solution.theta.transpose();
    previous = std::move(solution);
  }
  return out;
}
} // namespace htmr::emr::bench_thumb_detail
