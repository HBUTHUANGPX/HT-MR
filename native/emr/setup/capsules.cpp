#include "capsules.hpp"
#include "emr/dexterous/bench_thumb_random.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>

// CMake supplies the symbol and integer ABI of the selected pinned SVD
// profile. Raw VT signs matter to the reference's simplex and split.
#ifndef HTMR_SETUP_GESDD
#error "Define HTMR_SETUP_GESDD to the pinned profile's gesdd symbol"
#endif
#ifndef HTMR_SETUP_ILP64
#error "Define HTMR_SETUP_ILP64 to 0 (LP64) or 1 (ILP64)"
#endif
#if HTMR_SETUP_ILP64 == 1
using SetupLapackInt = int64_t;
#elif HTMR_SETUP_ILP64 == 0
using SetupLapackInt = int32_t;
#else
#error "HTMR_SETUP_ILP64 must be 0 or 1"
#endif
extern "C" void HTMR_SETUP_GESDD(const char *, const SetupLapackInt *,
                                 const SetupLapackInt *, double *,
                                 const SetupLapackInt *, double *, double *,
                                 const SetupLapackInt *, double *,
                                 const SetupLapackInt *, double *,
                                 const SetupLapackInt *, SetupLapackInt *,
                                 SetupLapackInt *);

#if HTMR_SETUP_ILP64
#define CAPSULE_GEMV scipy_cblas_dgemv64_
#define CAPSULE_DDOT scipy_cblas_ddot64_
#else
#define CAPSULE_GEMV scipy_cblas_dgemv
#define CAPSULE_DDOT scipy_cblas_ddot
#endif
extern "C" void CAPSULE_GEMV(int, int, SetupLapackInt, SetupLapackInt, double,
                             const double *, SetupLapackInt, const double *,
                             SetupLapackInt, double, double *, SetupLapackInt);
extern "C" double CAPSULE_DDOT(SetupLapackInt, const double *, SetupLapackInt,
                               const double *, SetupLapackInt);

namespace htmr::emr::setup::capsule_detail {
namespace {
constexpr double pi = 3.141592653589793238462643383279502884;
using Endpoints = Eigen::Matrix<double, 6, 1>;
Points select(const Points &p, const std::vector<int> &indices) {
  Points q(indices.size(), 3);
  for (size_t i = 0; i < indices.size(); ++i)
    q.row(i) = p.row(indices[i]);
  return q;
}
Points vertices(const Part &p) { return geometry::part_vertices(p, 400); }
Points concatenate(const std::vector<Points> &ps) {
  Eigen::Index n = 0;
  for (const auto &p : ps)
    n += p.rows();
  Points out(n, 3);
  n = 0;
  for (const auto &p : ps) {
    out.middleRows(n, p.rows()) = p;
    n += p.rows();
  }
  return out;
}
Vec3 mean_points(const Points &x) {
  Vec3 c = Vec3::Zero();
  for (int i = 0; i < x.rows(); ++i)
    c += x.row(i).transpose();
  return c / double(x.rows());
}
double dot3(const Vec3 &a, const Vec3 &b) {
  return CAPSULE_DDOT(3, a.data(), 1, b.data(), 1);
}
Eigen::VectorXd project(const Points &x, const Vec3 &u) {
  Eigen::VectorXd t(x.rows());
  if (x.rows())
    CAPSULE_GEMV(101, 111, static_cast<SetupLapackInt>(x.rows()), 3, 1.,
                 x.data(), 3, u.data(), 1, 0., t.data(), 1);
  return t;
}
Eigen::VectorXd distances(const Points &x, const Vec3 &a, const Vec3 &b) {
  const Vec3 ab = b - a;
  Points shifted = x.rowwise() - a.transpose();
  Eigen::VectorXd t = project(shifted, ab);
  double den = std::max(dot3(ab, ab), 1e-18);
  for (int i = 0; i < x.rows(); ++i) {
    double v = std::clamp(t[i] / den, 0., 1.);
    Vec3 delta = x.row(i).transpose() - (a + v * ab);
    t[i] = std::sqrt((delta[0] * delta[0] + delta[1] * delta[1]) +
                     delta[2] * delta[2]);
  }
  return t;
}
double radius(const Points &x, const Vec3 &a, const Vec3 &b) {
  return distances(x, a, b).maxCoeff();
}
// scipy.optimize._minimize_neldermead, non-adaptive defaults. In particular,
// maxiter is 6000 with no implicit maxfev limit when maxiter was supplied.
std::pair<Endpoints, double> minimize(const Points &x, const Endpoints &z) {
  std::array<Endpoints, 7> sim;
  std::array<double, 7> f;
  auto cost = [&](const Endpoints &q) {
    CapsulePart c{q.head<3>(), q.tail<3>(),
                  radius(x, q.head<3>(), q.tail<3>())};
    return volume(c);
  };
  sim[0] = z;
  for (int k = 0; k < 6; ++k) {
    sim[k + 1] = z;
    sim[k + 1][k] = z[k] != 0 ? 1.05 * z[k] : .00025;
  }
  for (int k = 0; k < 7; ++k)
    f[k] = cost(sim[k]);
  auto sort = [&]() {
    auto ix = simplex_order(f);
    auto ss = sim;
    auto ff = f;
    for (int k = 0; k < 7; ++k) {
      sim[k] = ss[ix[k]];
      f[k] = ff[ix[k]];
    }
  };
  sort();
  sort(); // SciPy sorts both in the initialization finally block and after it.
  for (int iteration = 1; iteration < 6000; ++iteration) {
    double dx = 0, df = 0;
    for (int k = 1; k < 7; ++k) {
      dx = std::max(dx, (sim[k] - sim[0]).cwiseAbs().maxCoeff());
      df = std::max(df, std::abs(f[k] - f[0]));
    }
    if (dx <= 1e-6 && df <= 1e-12)
      break;
    Endpoints mean = Endpoints::Zero();
    for (int k = 0; k < 6; ++k)
      mean += sim[k];
    mean /= 6.;
    Endpoints xr = 2. * mean - sim[6];
    double fr = cost(xr);
    bool shrink = false;
    if (fr < f[0]) {
      Endpoints xe = 3. * mean - 2. * sim[6];
      double fe = cost(xe);
      if (fe < fr) {
        sim[6] = xe;
        f[6] = fe;
      } else {
        sim[6] = xr;
        f[6] = fr;
      }
    } else if (fr < f[5]) {
      sim[6] = xr;
      f[6] = fr;
    } else if (fr < f[6]) {
      Endpoints xc = 1.5 * mean - .5 * sim[6];
      double fc = cost(xc);
      if (fc <= fr) {
        sim[6] = xc;
        f[6] = fc;
      } else
        shrink = true;
    } else {
      Endpoints xc = .5 * mean + .5 * sim[6];
      double fc = cost(xc);
      if (fc < f[6]) {
        sim[6] = xc;
        f[6] = fc;
      } else
        shrink = true;
    }
    if (shrink)
      for (int k = 1; k < 7; ++k) {
        sim[k] = sim[0] + .5 * (sim[k] - sim[0]);
        f[k] = cost(sim[k]);
      }
    sort();
  }
  return {sim[0], f[0]};
}
} // namespace
// Scalar form of the pinned NumPy x86-simd-sort eight-lane argsort
// network. Keep the current lane on equal keys; stable_sort changes the
// Nelder-Mead trajectory on symmetric hulls. The eighth lane is padding.
std::array<int, 7> simplex_order(const std::array<double, 7> &costs) {
  std::array<double, 8> values;
  std::copy(costs.begin(), costs.end(), values.begin());
  values[7] = std::numeric_limits<double>::infinity();
  std::array<int, 8> indices{0, 1, 2, 3, 4, 5, 6, 7};
  constexpr std::array<int, 6> partners{1, 3, 1, 7, 2, 1},
      masks{0xaa, 0xcc, 0xaa, 0xf0, 0xcc, 0xaa};
  for (int stage = 0; stage < 6; ++stage) {
    auto old = values;
    auto ix = indices;
    for (int lane = 0; lane < 8; ++lane) {
      int other = lane ^ partners[stage];
      bool maximum = (masks[stage] >> lane) & 1;
      if (maximum ? old[other] > old[lane] : old[other] < old[lane]) {
        values[lane] = old[other];
        indices[lane] = ix[other];
      }
    }
  }
  std::array<int, 7> result;
  std::copy_n(indices.begin(), 7, result.begin());
  return result;
}
Vec3 principal_axis(const Points &x, int axis) {
  if (axis < 0 || axis > 2 || x.rows() < 3 || !x.allFinite())
    throw std::invalid_argument(
        "principal axis requires three finite points and axis 0, 1 or 2");
  if (x.rows() > std::numeric_limits<SetupLapackInt>::max())
    throw std::overflow_error(
        "capsule PCA point count exceeds selected LAPACK integer ABI");
  const SetupLapackInt rows = static_cast<SetupLapackInt>(x.rows()), cols = 3,
                       ldu = rows, ldvt = 3;
  SetupLapackInt info = 0, lwork = -1, iwork[24];
  Eigen::MatrixXd centered = x.rowwise() - mean_points(x).transpose();
  Eigen::MatrixXd left(rows, 3);
  Eigen::Matrix3d vt;
  double singular[3], query;
  const char job = 'S';
  HTMR_SETUP_GESDD(&job, &rows, &cols, centered.data(), &rows, singular,
                   left.data(), &ldu, vt.data(), &ldvt, &query, &lwork, iwork,
                   &info);
  if (info || !std::isfinite(query) || query < 1)
    throw std::runtime_error("capsule PCA gesdd workspace query failed");
  if (static_cast<long double>(query) >
      static_cast<long double>(std::numeric_limits<SetupLapackInt>::max()))
    throw std::overflow_error(
        "capsule PCA workspace exceeds selected LAPACK integer ABI");
  lwork = static_cast<SetupLapackInt>(query);
  std::vector<double> work(lwork);
  centered = x.rowwise() - mean_points(x).transpose();
  HTMR_SETUP_GESDD(&job, &rows, &cols, centered.data(), &rows, singular,
                   left.data(), &ldu, vt.data(), &ldvt, work.data(), &lwork,
                   iwork, &info);
  if (info)
    throw std::runtime_error("capsule PCA gesdd did not converge");
  return vt.row(axis).transpose();
}
double point_distance(const Vec3 &x, const Vec3 &a, const Vec3 &b) {
  Vec3 ab = b - a;
  double t =
      std::clamp((x - a).dot(ab) / std::max(ab.squaredNorm(), 1e-18), 0., 1.);
  return (x - (a + t * ab)).norm();
}
double segment_distance(const Vec3 &a0, const Vec3 &a1, const Vec3 &b0,
                        const Vec3 &b1, double eps) {
  Vec3 d1 = a1 - a0, d2 = b1 - b0, r = a0 - b0;
  double a = d1.squaredNorm(), e = d2.squaredNorm(), f = d2.dot(r),
         c = d1.dot(r), b = d1.dot(d2), den = a * e - b * b;
  double s = den > eps ? std::clamp((b * f - c * e) / den, 0., 1.) : 0.;
  if (e <= eps)
    s = std::clamp(-c / (a > eps ? a : 1.), 0., 1.);
  if (a <= eps)
    s = 0.;
  double t = e > eps ? (b * s + f) / e : 0., tc = std::clamp(t, 0., 1.);
  if (t != tc && a > eps)
    s = std::clamp((tc * b - c) / a, 0., 1.);
  return (a0 + s * d1 - b0 - tc * d2).norm();
}
double volume(const CapsulePart &c) {
  return pi * c.radius * c.radius *
             std::sqrt(dot3(Vec3(c.p1 - c.p0), Vec3(c.p1 - c.p0))) +
         4. / 3. * pi * std::pow(c.radius, 3);
}
CapsulePart fit_capsule(const Points &x) {
  if (x.rows() < 3 || !x.allFinite())
    throw std::invalid_argument(
        "capsule fitting requires at least three finite points");
  Vec3 c = mean_points(x), u = principal_axis(x, 0);
  Eigen::VectorXd t = project(Points(x.rowwise() - c.transpose()), u);
  Endpoints best;
  double value = std::numeric_limits<double>::infinity();
  for (double factor : {.2, .5, .8}) {
    Endpoints z;
    z << c + factor * t.minCoeff() * u, c + factor * t.maxCoeff() * u;
    auto result = minimize(x, z);
    if (result.second < value) {
      best = result.first;
      value = result.second;
    }
  }
  return {best.head<3>(), best.tail<3>(),
          radius(x, best.head<3>(), best.tail<3>())};
}
Points surface_sample(const std::vector<Part> &parts, double n_per_area) {
  if (parts.empty())
    throw std::invalid_argument("empty capsule parts");
  umr::Pcg64 rng(0);
  std::vector<Points> out;
  for (const auto &p : parts) {
    Points v = vertices(p);
    auto hull = convex_hull(v);
    std::vector<double> areas;
    for (const auto &f : hull.faces) {
      Vec3 ab = v.row(f[1]) - v.row(f[0]), ac = v.row(f[2]) - v.row(f[0]);
      areas.push_back(.5 * ab.cross(ac).norm());
    }
    // n is based on the triangle-area reduction, not Qhull's stored area:
    // their last bits can straddle an integer sample-count boundary.
    auto sum = [](const std::vector<double> &a) {
      auto reduce = [&](auto &&self, size_t begin, size_t n) -> double {
        if (n < 8) {
          double s = -0.;
          for (size_t i = 0; i < n; ++i)
            s += a[begin + i];
          return s;
        }
        if (n <= 128) {
          std::array<double, 8> r;
          for (size_t i = 0; i < 8; ++i)
            r[i] = a[begin + i];
          size_t i = 8;
          for (; i < n - n % 8; i += 8)
            for (size_t k = 0; k < 8; ++k)
              r[k] += a[begin + i + k];
          double s =
              ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
          for (; i < n; ++i)
            s += a[begin + i];
          return s;
        }
        size_t n2 = (n / 2) & ~size_t(7);
        return self(self, begin, n2) + self(self, begin + n2, n - n2);
      };
      return reduce(reduce, 0, a.size());
    };
    int n = std::max(200, int(sum(areas) * n_per_area));
    out.push_back(hull_surface_samples(v, n, rng));
    out.push_back(v);
  }
  return concatenate(out);
}
Capsules split_two(const Points &verts, const Points &sample, int axis) {
  Vec3 c = mean_points(verts), u = principal_axis(verts, axis);
  Eigen::VectorXd t = project(Points(verts.rowwise() - c.transpose()), u);
  std::vector<double> sorted(t.data(), t.data() + t.size());
  std::sort(sorted.begin(), sorted.end());
  size_t n = sorted.size();
  double cut = n % 2 ? sorted[n / 2] : .5 * (sorted[n / 2 - 1] + sorted[n / 2]);
  for (int iter = 0; iter < 20; ++iter) {
    double lo = 0, hi = 0;
    int nl = 0, nh = 0;
    for (int i = 0; i < t.size(); ++i)
      if (t[i] <= cut) {
        lo += t[i];
        ++nl;
      } else {
        hi += t[i];
        ++nh;
      }
    if (!nl || !nh)
      throw std::runtime_error("two-means has an empty side");
    double next = .5 * (lo / nl + hi / nh);
    if (std::abs(next - cut) < 1e-9)
      break;
    cut = next;
  }
  Eigen::VectorXd ts = project(Points(sample.rowwise() - c.transpose()), u);
  std::array<std::vector<int>, 2> sides;
  for (int i = 0; i < sample.rows(); ++i)
    sides[ts[i] > cut].push_back(i);
  Capsules two;
  for (const auto &side : sides) {
    Points p = select(sample, side);
    two.push_back(fit_capsule(select(p, convex_hull(p).indices)));
  }
  auto dist0 = distances(sample, two[0].p0, two[0].p1),
       dist1 = distances(sample, two[1].p0, two[1].p1);
  double grow[2] = {0, 0};
  for (int i = 0; i < sample.rows(); ++i) {
    double d0 = dist0[i] - two[0].radius, d1 = dist1[i] - two[1].radius;
    int k = d1 < d0;
    grow[k] = std::max(grow[k], k ? d1 : d0);
  }
  for (int k = 0; k < 2; ++k)
    two[k].radius += grow[k];
  return two;
}
std::pair<Capsules, Json> fit_link(const std::vector<Part> &parts,
                                   bool force_two, const std::vector<int> &axes,
                                   double shrink, double two_ratio) {
  if (parts.empty() || axes.empty())
    throw std::invalid_argument(
        "capsule parts and split axes must not be empty");
  std::vector<Points> all;
  double hull_volume = 0;
  for (const auto &p : parts) {
    all.push_back(vertices(p));
    hull_volume += convex_hull(all.back()).volume;
  }
  Points verts = concatenate(all);
  if (parts.size() == 1)
    verts = select(verts, convex_hull(verts).indices);
  Points sample = surface_sample(parts);
  Capsules one{fit_capsule(verts)}, two;
  double v1 = volume(one[0]), v2 = std::numeric_limits<double>::infinity();
  for (int axis : axes) {
    auto candidate = split_two(verts, sample, axis);
    double v = volume(candidate[0]) + volume(candidate[1]);
    if (v < v2) {
      two = std::move(candidate);
      v2 = v;
    }
  }
  Capsules caps = (force_two || v2 <= two_ratio * v1) ? two : one;
  if (shrink > 0)
    for (auto &cap : caps)
      cap.radius = std::max(cap.radius - shrink, .7 * cap.radius);
  double outside = 0, vc = 0;
  Eigen::VectorXd gap = Eigen::VectorXd::Constant(
      sample.rows(), std::numeric_limits<double>::infinity());
  for (const auto &cap : caps) {
    vc += volume(cap);
    Eigen::VectorXd d = distances(sample, cap.p0, cap.p1);
    for (int i = 0; i < sample.rows(); ++i)
      gap[i] = std::min(gap[i], d[i] - cap.radius);
  }
  outside = std::max(0., gap.maxCoeff());
  Json report = {{"capsules", caps.size()},
                 {"volume_one_l", rounded(1e3 * v1, 4)},
                 {"volume_two_l", rounded(1e3 * v2, 4)},
                 {"volume_over_hulls", rounded(vc / hull_volume, 3)},
                 {"sample_points", sample.rows()},
                 {"max_outside_mm", rounded(1e3 * outside, 4)}};
  if (force_two)
    report["forced_two"] = true;
  if (shrink > 0)
    report["shrink_mm"] = rounded(1e3 * shrink, 3);
  return {caps, report};
}
std::pair<Json, Json> false_contact_pairs(
    Context &ctx, const CapsuleMap &caps,
    const std::vector<std::pair<std::string, std::string>> &pairs, int samples,
    int max_tree_distance, uint64_t seed) {
  return false_contact_pairs(ctx.robot->mj_model(), ctx.robot->mj_data(),
                             ctx.robot->evaluation_geoms(), caps, pairs,
                             samples, max_tree_distance, seed);
}
std::pair<Json, Json> false_contact_pairs(
    const mjModel &m, mjData &d, const std::set<int> &eval_geoms,
    const CapsuleMap &caps,
    const std::vector<std::pair<std::string, std::string>> &pairs, int samples,
    int max_tree_distance, uint64_t seed) {
  if (samples <= 0)
    throw std::invalid_argument("pair-samples must be positive");
  umr::Pcg64 rng(seed);
  Json excluded = Json::array(), report = Json::object();
  auto ancestors = [&](int body) {
    std::vector<int> path;
    for (;;) {
      path.push_back(body);
      if (body == 0)
        break;
      body = m.body_parentid[body];
    }
    return path;
  };
  int free_adr = -1;
  for (int j = 0; j < m.njnt; ++j)
    if (m.jnt_type[j] == mjJNT_FREE) {
      free_adr = m.jnt_qposadr[j];
      break;
    }
  for (const auto &[a, b] : pairs) {
    int ia = mj_name2id(&m, mjOBJ_BODY, a.c_str()),
        ib = mj_name2id(&m, mjOBJ_BODY, b.c_str());
    if (ia < 0 || ib < 0)
      throw std::invalid_argument("false-contact pair names an unknown body");
    auto pa = ancestors(ia), pb = ancestors(ib);
    int common = 0;
    for (int p : pa)
      if (std::find(pb.begin(), pb.end(), p) != pb.end()) {
        common = p;
        break;
      }
    int td = int(std::find(pa.begin(), pa.end(), common) - pa.begin()) +
             int(std::find(pb.begin(), pb.end(), common) - pb.begin());
    if (td > max_tree_distance || !caps.count(a) || !caps.count(b))
      continue;
    std::vector<int> joints, ga, gb;
    for (const auto &path : {pa, pb})
      for (int body : path) {
        if (body == common)
          break;
        for (int j = m.body_jntadr[body];
             j < m.body_jntadr[body] + m.body_jntnum[body]; ++j)
          if (m.jnt_type[j] == mjJNT_HINGE)
            joints.push_back(j);
      }
    for (int g : eval_geoms) {
      if (m.geom_bodyid[g] == ia)
        ga.push_back(g);
      if (m.geom_bodyid[g] == ib)
        gb.push_back(g);
    }
    if (ga.empty() || gb.empty())
      throw std::runtime_error(
          "false-contact pair has no evaluation geoms: " + a + " / " + b);
    int cap_overlap = 0, mesh_overlap = 0, false_overlap = 0;
    for (int s = 0; s < samples; ++s) {
      mju_copy(d.qpos, m.qpos0, m.nq);
      if (free_adr >= 0)
        d.qpos[free_adr + 2] = 2.;
      for (int j : joints)
        d.qpos[m.jnt_qposadr[j]] = bench_thumb_detail::uniform(
            rng, m.jnt_range[2 * j], m.jnt_range[2 * j + 1]);
      mj_kinematics(&m, &d);
      double md = std::numeric_limits<double>::infinity(), fromto[6] = {};
      for (int g1 : ga)
        for (int g2 : gb)
          md = std::min(md, mj_geomDistance(&m, &d, g1, g2, .05, fromto));
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> ra(d.xmat +
                                                                        9 * ia),
          rb(d.xmat + 9 * ib);
      Eigen::Map<const Vec3> xa(d.xpos + 3 * ia), xb(d.xpos + 3 * ib);
      double cd = std::numeric_limits<double>::infinity();
      for (const auto &ca : caps.at(a))
        for (const auto &cb : caps.at(b))
          cd = std::min(cd, segment_distance(xa + ra * ca.p0, xa + ra * ca.p1,
                                             xb + rb * cb.p0, xb + rb * cb.p1) -
                                ca.radius - cb.radius);
      cap_overlap += cd < 0;
      mesh_overlap += md < 0;
      false_overlap += cd < 0 && md >= 0;
    }
    report[a + " / " + b] = {
        {"tree_distance", td},
        {"capsule_overlap", rounded(double(cap_overlap) / samples, 4)},
        {"geometry_overlap", rounded(double(mesh_overlap) / samples, 4)}};
    if (mesh_overlap == 0 && false_overlap > 0)
      excluded.push_back(Json::array({a, b}));
  }
  return {excluded, report};
}
} // namespace htmr::emr::setup::capsule_detail

namespace htmr::emr::setup {
namespace {
std::vector<std::string> comma_strings(const std::string &text) {
  std::vector<std::string> out;
  std::istringstream in(text);
  std::string item;
  while (std::getline(in, item, ','))
    if (!item.empty())
      out.push_back(item);
  return out;
}
double number(const std::string &text) {
  size_t used = 0;
  double value = std::stod(text, &used);
  if (used != text.size() || !std::isfinite(value))
    throw std::invalid_argument("invalid finite number: " + text);
  return value;
}
int integer(const std::string &text) {
  size_t used = 0;
  int value = std::stoi(text, &used);
  if (used != text.size())
    throw std::invalid_argument("invalid integer: " + text);
  return value;
}
bool contains_any(const std::string &name,
                  const std::vector<std::string> &terms) {
  return std::any_of(terms.begin(), terms.end(), [&](const auto &term) {
    return name.find(term) != std::string::npos;
  });
}
} // namespace
int capsules_main(int argc, char **argv) {
  try {
    std::string robot, two_links = "wrist_yaw,ankle", split_axes = "0,1,2",
                       shrink_links, out_arg;
    double two_ratio = .8, shrink_mm = 5.;
    int pair_samples = 2000, pair_tree_distance = 4;
    for (int i = 1; i < argc; ++i) {
      std::string key = argv[i], value;
      auto eq = key.find('=');
      if (eq != std::string::npos) {
        value = key.substr(eq + 1);
        key.resize(eq);
      } else if (key != "--help" && key != "-h") {
        if (i + 1 >= argc || std::string(argv[i + 1]).starts_with("--") ||
            std::string(argv[i + 1]) == "-h")
          throw std::invalid_argument("missing value for " + key);
        value = argv[++i];
      }
      if (key == "--help" || key == "-h") {
        std::cout << "Fit one or two collision capsules per link to MuJoCo "
                     "evaluation geometry.\nUsage: capsules --robot ROBOT "
                     "[--two-ratio 0.8] [--pair-samples 2000]\n  "
                     "[--pair-tree-distance 4] [--two-links wrist_yaw,ankle] "
                     "[--split-axes 0,1,2]\n  [--shrink-mm 5] [--shrink-links "
                     "SUBSTRINGS] [--out PATH]\n";
        return 0;
      } else if (key == "--robot")
        robot = value;
      else if (key == "--two-ratio")
        two_ratio = number(value);
      else if (key == "--pair-samples")
        pair_samples = integer(value);
      else if (key == "--pair-tree-distance")
        pair_tree_distance = integer(value);
      else if (key == "--two-links")
        two_links = value;
      else if (key == "--split-axes")
        split_axes = value;
      else if (key == "--shrink-mm")
        shrink_mm = number(value);
      else if (key == "--shrink-links")
        shrink_links = value;
      else if (key == "--out")
        out_arg = value;
      else
        throw std::invalid_argument("unrecognized argument: " + key);
    }
    if (robot.empty())
      throw std::invalid_argument("--robot is required");
    if (pair_samples <= 0)
      throw std::invalid_argument("--pair-samples must be positive");
    if (split_axes.empty() || split_axes.front() == ',' ||
        split_axes.back() == ',' || split_axes.find(",,") != std::string::npos)
      throw std::invalid_argument("--split-axes contains an empty axis");
    std::vector<int> axes;
    for (const auto &a : comma_strings(split_axes)) {
      size_t used = 0;
      int axis = std::stoi(a, &used);
      if (used != a.size() || axis < 0 || axis > 2)
        throw std::invalid_argument("--split-axes must contain axes 0, 1 or 2");
      axes.push_back(axis);
    }
    if (axes.empty())
      throw std::invalid_argument("--split-axes is empty");
    Context ctx(robot);
    Path out = out_arg.empty() ? ctx.roots.config / "robots" / "collision" /
                                     (ctx.name + "_capsules.yml")
                               : Path(out_arg);
    if (out.is_relative())
      out = ctx.roots.package / out;
    const auto &eval_geoms = ctx.robot->evaluation_geoms();
    auto parts =
        eval_geoms.empty()
            ? std::map<std::string, std::vector<Part>>{}
            : ctx.parts(std::vector<int>(eval_geoms.begin(), eval_geoms.end()));
    capsule_detail::CapsuleMap caps;
    Json reports = Json::object(), serialized = Json::object();
    int count = 0;
    auto force_terms = comma_strings(two_links),
         shrink_terms = comma_strings(shrink_links);
    for (const auto &link : ctx.links) {
      auto found = parts.find(link);
      if (found == parts.end())
        continue;
      double shrink = shrink_terms.empty() || contains_any(link, shrink_terms)
                          ? 1e-3 * shrink_mm
                          : 0.;
      auto fitted = capsule_detail::fit_link(found->second,
                                             contains_any(link, force_terms),
                                             axes, shrink, two_ratio);
      caps[link] = fitted.first;
      reports[link] = fitted.second;
      serialized[link] = Json::array();
      for (const auto &c : fitted.first)
        serialized[link].push_back({{"p0", vector_json(c.p0, 6)},
                                    {"p1", vector_json(c.p1, 6)},
                                    {"radius", rounded(c.radius + 5e-7, 6)}});
      count += fitted.first.size();
      auto &r = fitted.second;
      std::cout << std::left << std::setw(28) << link << " "
                << fitted.first.size() << " capsule(s), volume " << std::fixed
                << std::setprecision(2) << r["volume_over_hulls"].get<double>()
                << " x hulls, one " << std::setprecision(3)
                << r["volume_one_l"].get<double>() << " l / two "
                << r["volume_two_l"].get<double>()
                << " l, outside <= " << r["max_outside_mm"] << " mm"
                << std::endl;
    }
    auto [excluded, pair_report] = capsule_detail::false_contact_pairs(
        ctx, caps, ctx.default_pairs(), pair_samples, pair_tree_distance);
    std::cout << "excluded link pairs (capsules overlap, geometry never does): "
              << excluded << '\n';
    Path model = ctx.model_path();
    Json meta = {
        {"robot", ctx.name},
        {"generator", "scripts/setup/fit_collision_capsules.py"},
        {"source_model",
         "assets:" +
             model.lexically_relative(ctx.roots.assets).generic_string()},
        {"source_model_sha256", sha256(model)},
        {"geometry", "MuJoCo-compiled evaluation geometry (" + ctx.geometry +
                         "; mesh convex hulls) in link frames at qpos0"},
        {"two_ratio", two_ratio},
        {"two_links", force_terms},
        {"split_axes", axes},
        {"shrink_mm", shrink_mm},
        {"shrink_links", shrink_terms},
        {"num_capsules", count},
        {"links", reports},
        {"pair_check",
         {{"note", "self-collision link pairs of the default sphere set at "
                   "most tree_distance joints apart: share of random poses of "
                   "the joints between the two links (uniform in their limits) "
                   "in which the capsules / the evaluation geoms overlap; "
                   "exclude_pairs: geometry never overlaps, capsules do (rows "
                   "on them would only block motion)"},
          {"samples", pair_samples},
          {"tree_distance", pair_tree_distance},
          {"pairs", pair_report}}}};
    write_yaml(out,
               Json{{"meta", meta},
                    {"exclude_pairs", excluded},
                    {"capsules", serialized}},
               "scripts/setup/fit_collision_capsules.py");
    std::cout << "wrote " << out.string() << " (" << count << " capsules on "
              << caps.size() << " links)\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "fit_collision_capsules: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr::setup
