#include "interaction_mesh.hpp"
#include "emr/hoi/numpy_math.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include "emr/solver/qp.hpp"
#include "geometry_backend.hpp"
#include "numpy_profile.hpp"
#include "object_parts.hpp"
#include "trajectory_filter.hpp"
#include "umr/random.hpp"
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <functional>
#include <libqhull_r/qhull_ra.h>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#ifdef HTMR_INTERACTION_NUMPY_LAPACK
extern "C" void scipy_dgesdd_64_(const char *, const int64_t *, const int64_t *,
                                 double *, const int64_t *, double *, double *,
                                 const int64_t *, double *, const int64_t *,
                                 double *, const int64_t *, int64_t *,
                                 int64_t *);
#endif
namespace htmr::emr {
double HandFeasibilitySummary::fraction() const {
  return frame_count ? static_cast<double>(feasible_count) / frame_count
                     : std::numeric_limits<double>::quiet_NaN();
}
HandFeasibilitySummary summarize_hand_feasibility(const std::vector<bool> &flags) {
  return {static_cast<std::size_t>(std::count(flags.begin(), flags.end(), true)),
          flags.size()};
}
std::optional<double> InteractionMeshResult::feasible_frames() const {
  if (!feasibility) return std::nullopt;
  return feasibility->fraction();
}

namespace {
using V = Eigen::Vector3d;
using M = Eigen::MatrixXd;
// Original frame-products JIT: contraction-order FMA, independently checked
// in products-original-env-reductions.log. This is not a global dot policy.
M frame_product(const M &a, const M &b) {
  M out(a.rows(), b.cols());
  for (int i = 0; i < a.rows(); ++i)
    for (int j = 0; j < b.cols(); ++j) {
      double v = 0;
      for (int k = 0; k < a.cols(); ++k)
        v = std::fma(a(i, k), b(k, j), v);
      out(i, j) = v;
    }
  return out;
}
// The original three-output dot emits an unfused two-column vector body
// and a scalar FMA tail. Do not apply this order to arbitrary matrix products.
M frame_product3(const M &a, const M &b) {
  M out(a.rows(), 3);
  for (int i = 0; i < a.rows(); ++i)
    for (int j = 0; j < 3; ++j) {
      double v = a(i, 0) * b(0, j);
      for (int k = 1; k < a.cols(); ++k)
        v = j < 2 ? v + a(i, k) * b(k, j) : std::fma(a(i, k), b(k, j), v);
      out(i, j) = v;
    }
  return out;
}
// Output conversion follows SciPy intrinsic XYZ quaternion composition,
// separately from the JAX solver Euler matrix arithmetic.
Eigen::Matrix3d output_euler(const V &e) {
  auto compose = [](const Eigen::Vector4d &p, const Eigen::Vector4d &q) {
    Eigen::Vector4d out;
    out.head<3>() = p[3] * q.head<3>() + q[3] * p.head<3>() +
                    p.head<3>().cross(q.head<3>());
    out[3] = ((p[3] * q[3] - p[0] * q[0]) - p[1] * q[1]) - p[2] * q[2];
    return out;
  };
  Eigen::Vector4d q(std::sin(e[0] / 2), 0, 0, std::cos(e[0] / 2));
  q = compose(q, Eigen::Vector4d(0, std::sin(e[1] / 2), 0, std::cos(e[1] / 2)));
  q = compose(q, Eigen::Vector4d(0, 0, std::sin(e[2] / 2), std::cos(e[2] / 2)));
  double x = q[0], y = q[1], z = q[2], w = q[3], x2 = x * x, y2 = y * y,
         z2 = z * z, w2 = w * w;
  double xy = x * y, zw = z * w, xz = x * z, yw = y * w, yz = y * z, xw = x * w;
  Eigen::Matrix3d out;
  out << x2 - y2 - z2 + w2, 2 * (xy - zw), 2 * (xz + yw), 2 * (xy + zw),
      -x2 + y2 - z2 + w2, 2 * (yz - xw), 2 * (xz - yw), 2 * (yz + xw),
      -x2 - y2 + z2 + w2;
  return out;
}
M output_product(const M &a, const M &b) {
  M out(a.rows(), b.cols());
  for (int i = 0; i < a.rows(); ++i)
    for (int j = 0; j < b.cols(); ++j) {
      double v = 0;
      for (int k = 0; k < a.cols(); ++k)
        v += a(i, k) * b(k, j);
      out(i, j) = v;
    }
  return out;
}

// Original clustered plane expression and unclustered einsum lower to
// different FMA orders in the pinned CPU whole-solver compilation.
double sample_plane_value(const V &n, const V &x, double offset,
                          bool clustered) {
  return std::fma(x[2], n[2],
                  clustered ? std::fma(x[0], n[0], x[1] * n[1])
                            : std::fma(x[1], n[1], x[0] * n[0])) +
         offset;
}
constexpr double inf = std::numeric_limits<double>::infinity();
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
Eigen::Matrix3d op() {
  Eigen::Matrix3d r;
  r << 0, 0, -1, -1, 0, 0, 0, 1, 0;
  return r;
}
Eigen::Matrix3d euler(const V &e) {
  Eigen::Matrix3d rx, ry, rz;
  double a = std::cos(e[0]), b = std::sin(e[0]), c = std::cos(e[1]),
         d = std::sin(e[1]), g = std::cos(e[2]), h = std::sin(e[2]);
  rx << 1, 0, 0, 0, a, -b, 0, b, a;
  ry << c, 0, d, 0, 1, 0, -d, 0, c;
  rz << g, -h, 0, h, g, 0, 0, 0, 1;
  return frame_product(frame_product(rx, ry), rz);
}
Eigen::Vector4d quaternion(const Eigen::Matrix3d &R, bool fused_root = false) {
  double t = (R(0, 0) + R(1, 1)) + R(2, 2);
  Eigen::Vector4d choices(t, R(0, 0), R(1, 1), R(2, 2));
  Eigen::Index k;
  choices.maxCoeff(&k);
  Eigen::Vector4d q;
  if (k == 0)
    q << 1 + t, R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1);
  else if (k == 1)
    q << R(2, 1) - R(1, 2), 1 + 2 * R(0, 0) - t, R(0, 1) + R(1, 0),
        R(0, 2) + R(2, 0);
  else if (k == 2)
    q << R(0, 2) - R(2, 0), R(0, 1) + R(1, 0), 1 + 2 * R(1, 1) - t,
        R(1, 2) + R(2, 1);
  else
    q << R(1, 0) - R(0, 1), R(0, 2) + R(2, 0), R(1, 2) + R(2, 1),
        1 + 2 * R(2, 2) - t;
  // Whole-JIT root conversion combines the two normalization denominators.
  auto norm4 = [](const Eigen::Vector4d &v) {
    return std::sqrt(std::fma(
        v[3], v[3], std::fma(v[2], v[2], std::fma(v[0], v[0], v[1] * v[1]))));
  };
  double n1 = norm4(q);
  Eigen::Vector4d normalized = q / n1;
  return fused_root ? Eigen::Vector4d(q / (n1 * norm4(normalized)))
                    : normalized;
}
V solver_point(const Eigen::Matrix4d &t, const V &p) {
  return frame_product(t.topLeftCorner<3, 3>(), p) + t.topRightCorner<3, 1>();
}
V point(const Eigen::Matrix4d &t, const V &p) {
  return t.topLeftCorner<3, 3>() * p + t.topRightCorner<3, 1>();
}
std::vector<int> order(const std::vector<double> &v) {
  std::vector<int> o(v.size());
  std::iota(o.begin(), o.end(), 0);
  std::stable_sort(o.begin(), o.end(),
                   [&](int a, int b) { return v[a] < v[b]; });
  return o;
}
double area(const HandMesh &m) {
  double a = 0;
  for (const auto &f : m.faces)
    a += (m.vertices[f[1]] - m.vertices[f[0]])
             .cross(m.vertices[f[2]] - m.vertices[f[0]])
             .norm() *
         .5;
  return a;
}
Eigen::Matrix4d body_pose(const HandObjectBody &b, size_t t) {
  return b.poses.empty() ? Eigen::Matrix4d::Identity() : b.poses.at(t);
}
std::pair<double, double> segments(const V &p0, const V &p1, const V &q0,
                                   const V &q1, bool tail = false) {
  V d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
  // SIMD body versus scalar tail of the original batched segment reductions.
  auto dot = [&](const V &a, const V &b) {
    return tail ? std::fma(a[2], b[2], std::fma(a[0], b[0], a[1] * b[1]))
                : (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
  };
  auto crossdot = [&](const V &a, const V &b) {
    return tail ? std::fma(a[2], b[2], std::fma(a[1], b[1], a[0] * b[0]))
                : dot(a, b);
  };
  double a = dot(d1, d1), e = dot(d2, d2), b = crossdot(d1, d2),
         c = crossdot(d1, r), f = crossdot(d2, r), as = std::max(a, 1e-12),
         es = std::max(e, 1e-12), den = std::fma(a, e, -b * b);
  auto clip = [](double x) { return std::clamp(x, 0., 1.); };
  double s = den <= 1e-12 * as * es ? 0 : clip(std::fma(b, f, -c * e) / den),
         t = std::fma(b, s, f) / es;
  if (t < 0)
    s = clip(-c / as);
  else if (t > 1)
    s = clip((b - c) / as);
  t = clip(t);
  if (e <= 1e-12) {
    s = clip(-c / as);
    t = 0;
  }
  return {s, t};
}
} // namespace
InteractionKeypointMap InteractionKeypointMap::for_robot(const std::string &n) {
  InteractionKeypointMap m;
  std::vector<std::string> l;
  if (n == "sharpa_wave") {
    l = {"right_hand_C_MC", "right_thumb_MC", "right_thumb_MCP_VL",
         "right_thumb_DP", "right_thumb_fingertip"};
    m.palm_links = {"right_index_MCP_VL", "right_middle_MCP_VL"};
    m.collision_excluded = {"right_thumb_CMC_VL"};
    for (std::string f : {"index", "middle", "ring", "pinky"}) {
      for (std::string s : {"PP", "MP", "DP", "fingertip"})
        l.push_back("right_" + f + "_" + s);
      m.collision_excluded.push_back("right_" + f + "_MCP_VL");
    }
  } else if (n == "unitree_dex5") {
    l = {"base_link00", "Link_12R", "Link_13R", "Link_14R", "thumb_tip_R"};
    m.palm_links = {"Link_22R", "Link_32R"};
    m.collision_excluded = {"Link_11R"};
    int k = 2;
    for (std::string f : {"index", "middle", "ring", "pinky"}) {
      for (int j = 2; j <= 4; ++j)
        l.push_back("Link_" + std::to_string(k) + std::to_string(j) + "R");
      l.push_back(f + "_tip_R");
      m.collision_excluded.push_back("Link_" + std::to_string(k++) + "1R");
    }
  } else
    throw std::invalid_argument("interaction mesh: no keypoint map for " + n);
  std::copy(l.begin(), l.end(), m.links.begin());
  return m;
}
Eigen::Matrix3d interaction_palm_frame(const InteractionKeypoints &kp) {
  Eigen::Matrix3d p;
  p.row(0) = kp.row(0);
  p.row(1) = kp.row(5);
  p.row(2) = kp.row(9);
  V x = p.row(0) - p.row(2);
  p.rowwise() -= p.colwise().mean().eval();
  V normal;
#ifdef HTMR_INTERACTION_NUMPY_LAPACK
  int64_t n = 3, info = 0, lwork = -1, iwork[24];
  double a[9], u[9], vt[9], singular[3], query;
  const char job = 'A';
  auto copy = [&]() {
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        a[j * 3 + i] = p(i, j);
  };
  copy();
  scipy_dgesdd_64_(&job, &n, &n, a, &n, singular, u, &n, vt, &n, &query, &lwork,
                   iwork, &info);
  need(info == 0 && std::isfinite(query) && query > 0,
       "interaction mesh: SVD workspace");
  lwork = static_cast<int64_t>(query);
  std::vector<double> work(lwork);
  copy();
  scipy_dgesdd_64_(&job, &n, &n, a, &n, singular, u, &n, vt, &n, work.data(),
                   &lwork, iwork, &info);
  need(info == 0, "interaction mesh: SVD failed");
  normal = V(vt[2], vt[5], vt[8]);
#else
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(p, Eigen::ComputeFullV);
  normal = svd.matrixV().col(2);
#endif
  x -= geometry_backend::dot3(x, normal) * normal;
  double xn = std::sqrt(geometry_backend::dot3(x, x));
  need(xn > 0, "interaction mesh: degenerate palm");
  x /= xn;
  V z = x.cross(normal);
  if (geometry_backend::dot3(z, V(p.row(1) - p.row(2))) < 0) {
    normal = -normal;
    z = -z;
  }
  Eigen::Matrix3d r;
  r << x, normal, z;
  return r;
}
M interaction_laplacian(const HandPoints &points, double decay) {
  need(points.size() >= 4, "interaction mesh: Delaunay needs four points");
  std::vector<double> coords;
  for (const auto &p : points)
    for (int j = 0; j < 3; ++j)
      coords.push_back(p[j]);
  qhT state;
  qhT *qh = &state;
  FILE *err = tmpfile();
  need(err, "interaction mesh: qhull error stream");
  qh_zero(qh, err);
  char flags[] = "qhull d Qbb Qc Qz Q12 Qt";
  int code = qh_new_qhull(qh, 3, points.size(), coords.data(), False, flags,
                          nullptr, err);
  std::vector<std::vector<int>> adj(points.size());
  if (!code) {
    facetT *facet;
    vertexT *vertex, **vertexp;
    FORALLfacets {
      if (facet->upperdelaunay)
        continue;
      std::vector<int> ids;
      FOREACHvertex_(facet->vertices) {
        int id = qh_pointid(qh, vertex->point);
        if (id >= 0 && id < int(points.size()))
          ids.push_back(id);
      }
      for (int a : ids)
        for (int b : ids)
          if (a != b &&
              std::find(adj[a].begin(), adj[a].end(), b) == adj[a].end())
            adj[a].push_back(b);
    }
  }
  qh_freeqhull(qh, !qh_ALL);
  int a, b;
  qh_memfreeshort(qh, &a, &b);
  fclose(err);
  need(code == 0, "interaction mesh: Delaunay failed");
  M L = M::Zero(points.size(), points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    std::vector<double> weights;
    for (int j : adj[i])
      weights.push_back(-decay * (points[j] - points[i]).norm());
    hoi::numpy_exp_inplace(weights);
    double sum = 0;
    for (size_t k = 0; k < adj[i].size(); ++k) {
      double w = weights[k];
      L(i, adj[i][k]) = -w;
      sum += w;
    }
    if (!adj[i].empty()) {
      L.row(i) /= sum > 1e-6 ? sum : 1;
      L(i, i) = 1;
    }
  }
  return L;
}
HandPoints interaction_sample_object(const HandMesh &m, const HandPoints &tips,
                                     int count, std::uint64_t seed,
                                     double sigma, double alpha) {
  need(count >= 0 && !m.faces.empty(),
       "interaction mesh: invalid object sampler");
  size_t N = m.faces.size();
  std::vector<double> a(N), curv(N, 0), prox(N), w(N);
  HandPoints normal(N), center(N);
  std::map<std::pair<int, int>, std::vector<int>> edges;
  for (size_t i = 0; i < N; ++i) {
    auto f = m.faces[i];
    for (int j = 0; j < 3; ++j)
      need(f[j] >= 0 && f[j] < int(m.vertices.size()),
           "interaction mesh: face index");
    V cross = (m.vertices[f[1]] - m.vertices[f[0]])
                  .cross(m.vertices[f[2]] - m.vertices[f[0]]);
    double len = cross.norm();
    a[i] = len * .5;
    normal[i] = len > 0 ? V(cross / len) : V::Zero();
    center[i] = (m.vertices[f[0]] + m.vertices[f[1]] + m.vertices[f[2]]) / 3;
    for (int j = 0; j < 3; ++j) {
      int x = f[j], y = f[(j + 1) % 3];
      if (x > y)
        std::swap(x, y);
      edges[{x, y}].push_back(i);
    }
  }
  bool adjacency = false;
  for (const auto &[_, fs] : edges)
    if (fs.size() == 2) {
      double angle = hand_numpy::acos(
          std::clamp(normal[fs[0]].dot(normal[fs[1]]), -1., 1.));
      curv[fs[0]] += angle;
      curv[fs[1]] += angle;
      adjacency = true;
    }
  auto normalize = [](std::vector<double> &v) {
    double max = 0;
    for (double &x : v) {
      if (!std::isfinite(x) || x <= 0)
        x = 0;
      max = std::max(max, x);
    }
    if (max > 0)
      for (double &x : v)
        x /= max;
  };
  if (adjacency)
    normalize(curv);
  else
    std::fill(curv.begin(), curv.end(), 1);
  for (size_t i = 0; i < N; ++i) {
    double d = inf;
    for (const V &t : tips)
      d = std::min(d, (center[i] - t).squaredNorm());
    prox[i] = -.5 * d / (sigma * sigma);
  }
  hoi::numpy_exp_inplace(prox);
  normalize(prox);
  double sum = 0;
  for (size_t i = 0; i < N; ++i) {
    w[i] = a[i] * (1 + curv[i] + alpha * prox[i]);
    sum += w[i];
  }
  if (!std::isfinite(sum) || sum <= 0) {
    w = a;
    sum = std::accumulate(a.begin(), a.end(), 0.);
  }
  need(sum > 0, "interaction mesh: zero surface area");
  double c = 0;
  for (double &x : w) {
    c += x / sum;
    x = c;
  }
  for (double &x : w)
    x /= c;
  umr::Pcg64 rng(seed);
  auto random = [&]() { return double(rng.next64() >> 11) * 0x1.0p-53; };
  std::vector<int> selected(count);
  for (int &i : selected)
    i = std::upper_bound(w.begin(), w.end(), random()) - w.begin();
  HandPoints out;
  for (int i : selected) {
    double su = std::sqrt(random()), v = random();
    auto f = m.faces.at(i);
    out.push_back((1 - su) * m.vertices[f[0]] +
                  su * (1 - v) * m.vertices[f[1]] + su * v * m.vertices[f[2]]);
  }
  return out;
}
InteractionMeshRetargeter::InteractionMeshRetargeter(
    const DexterousHandModel &m, InteractionMeshSettings s,
    InteractionKeypointMap map)
    : model_(m), settings_(s), map_(std::move(map)) {
  need(s.samples_per_link > 0 && s.rows_per_part > 0 && s.parts_per_link > 0 &&
           s.object_samples >= 0,
       "interaction mesh: invalid sample counts");
  need(map_.links[0] == m.robot().root_link(),
       "interaction mesh: keypoint zero must be robot root");
  Eigen::VectorXd x = Eigen::VectorXd::Zero(m.robot().nq());
  x[3] = 1;
  auto pose = m.robot().forward(x);
  for (const auto &l : map_.links)
    need(pose.links.count(l), "interaction mesh: unknown keypoint link");
  InteractionKeypoints pts = InteractionKeypoints::Zero();
  const auto &root = pose.links.at(map_.links[0]);
  for (int j = 0; j < 2; ++j)
    pts.row(j ? 9 : 5) =
        (root.topLeftCorner<3, 3>().transpose() *
         (pose.links.at(map_.palm_links[j]).topRightCorner<3, 1>() -
          root.topRightCorner<3, 1>()))
            .transpose();
  align_ = hand_numpy::matmul3(op().transpose(),
                               interaction_palm_frame(pts).transpose());
  std::map<int, HandPoints> groups;
  for (const auto &p : m.geometry().surface)
    if (std::find(map_.collision_excluded.begin(),
                  map_.collision_excluded.end(),
                  m.geometry().link_names.at(p.link)) ==
        map_.collision_excluded.end())
      groups[p.link].push_back(p.point);
  for (auto &[link, all] : groups) {
    LinkSamples l;
    l.link = link;
    if (int(all.size()) <= s.samples_per_link)
      l.points = all;
    else {
      V mean = V::Zero();
      for (const auto &p : all)
        mean += p;
      mean /= all.size();
      std::vector<double> d;
      for (const auto &p : all)
        d.push_back((p - mean).norm());
      int j = std::min_element(d.begin(), d.end()) - d.begin();
      for (size_t k = 0; k < all.size(); ++k)
        d[k] = (all[k] - all[j]).norm();
      for (int k = 0; k < s.samples_per_link; ++k) {
        l.points.push_back(all[j]);
        for (size_t a = 0; a < all.size(); ++a)
          d[a] = std::min(d[a], (all[a] - all[j]).norm());
        j = std::max_element(d.begin(), d.end()) - d.begin();
      }
    }
    l.center = V::Zero();
    for (const auto &p : l.points)
      l.center += p;
    l.center /= l.points.size();
    l.radius = 0;
    for (const auto &p : l.points)
      l.radius = std::max(l.radius, (p - l.center).norm());
    std::function<void(std::vector<int>)> split = [&](std::vector<int> ids) {
      if (int(ids.size()) <= std::max(s.cluster_size, 1)) {
        Cluster c;
        c.members = std::move(ids);
        c.center = V::Zero();
        for (int i : c.members)
          c.center += l.points[i];
        c.center /= c.members.size();
        c.radius = 0;
        for (int i : c.members)
          c.radius = std::max(c.radius, (l.points[i] - c.center).norm());
        l.clusters.push_back(std::move(c));
        return;
      }
      V low = l.points[ids[0]], high = low;
      for (int i : ids) {
        low = low.cwiseMin(l.points[i]);
        high = high.cwiseMax(l.points[i]);
      }
      Eigen::Index ax;
      (high - low).maxCoeff(&ax);
      std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
        return l.points[a][ax] < l.points[b][ax];
      });
      size_t half = ids.size() / 2;
      split({ids.begin(), ids.begin() + half});
      split({ids.begin() + half, ids.end()});
    };
    std::vector<int> ids(l.points.size());
    std::iota(ids.begin(), ids.end(), 0);
    split(ids);
    max_clusters_ = std::max(max_clusters_, int(l.clusters.size()));
    collision_.push_back(std::move(l));
  }
  need(!collision_.empty(), "interaction mesh: no collision samples");
}
std::vector<InteractionMeshFrame> InteractionMeshRetargeter::frame_data(
    const std::vector<InteractionKeypoints> &kp,
    const std::vector<HandObjectBody> &bodies,
    const std::vector<DexterousHandFrame> &parts,
    const std::vector<std::vector<double>> &widths, double fps,
    HandPoints *local, const HandObjectPartsTrace *part_trace) const {
  size_t T = kp.size();
  need(T > 0 && parts.size() == T && !bodies.empty() && std::isfinite(fps) &&
           fps > 0,
       "interaction mesh: invalid clip");
  const auto &s = settings_;
  std::vector<double> areas;
  double total = 0;
  for (const auto &b : bodies) {
    need(b.poses.empty() || b.poses.size() == T,
         "interaction mesh: object pose count");
    areas.push_back(area(b.mesh));
    total += areas.back();
  }
  need(total > 0, "interaction mesh: empty object surface");
  std::vector<int> count;
  std::vector<double> remain;
  int allocated = 0;
  for (double a : areas) {
    double share = s.object_samples * a / total;
    int n = std::floor(share);
    count.push_back(n);
    remain.push_back(-(share - n));
    allocated += n;
  }
  auto rank = order(remain);
  for (int i = 0; i < s.object_samples - allocated; ++i)
    ++count[rank[i]];
  HandPoints samples;
  std::vector<HandPoints> world(T);
  for (size_t i = 0; i < bodies.size(); ++i) {
    if (!count[i])
      continue;
    const auto &b = bodies[i];
    HandPoints tips;
    for (size_t t = 0; t < T; ++t) {
      auto P = body_pose(b, t);
      for (int j : {4, 8, 12, 16, 20})
        tips.push_back(P.topLeftCorner<3, 3>().transpose() *
                       (V(kp[t].row(j)) - P.topRightCorner<3, 1>()));
    }
    auto p = interaction_sample_object(b.mesh, tips, count[i], s.sampler_seed,
                                       s.sampler_sigma, s.sampler_alpha);
    samples.insert(samples.end(), p.begin(), p.end());
    for (size_t t = 0; t < T; ++t)
      for (const auto &x : p)
        world[t].push_back(point(body_pose(b, t), x));
  }
  if (local)
    *local = samples;
  std::vector<InteractionMeshFrame> out(T);
  for (size_t t = 0; t < T; ++t) {
    need(kp[t].allFinite(), "interaction mesh: nonfinite keypoints");
    auto &f = out[t];
    f.palm_origin = kp[t].row(0);
    f.palm_rotation = hand_numpy::matmul3(
        hand_numpy::matmul3(
            interaction_palm_frame((kp[t].rowwise() - kp[t].row(0)).eval()),
            op()),
        align_);
    HandPoints points;
    for (int j = 0; j < 21; ++j)
      points.push_back(f.palm_rotation.transpose() *
                       (V(kp[t].row(j)) - f.palm_origin));
    for (const auto &p : world[t])
      points.push_back(f.palm_rotation.transpose() * (p - f.palm_origin));
    M X(points.size(), 3);
    for (size_t j = 0; j < points.size(); ++j)
      X.row(j) = points[j];
    M L = interaction_laplacian(points, s.exp_decay_k);
    f.A = L.leftCols(21);
    f.C = hand_numpy::matmul(L.rightCols(samples.size()),
                             X.bottomRows(samples.size())) -
          hand_numpy::matmul(L, X);
    f.AtA = frame_product(f.A.transpose(), f.A);
    f.AtC = frame_product(f.A.transpose(), f.C);
    int e = 0;
    for (int finger = 0; finger < 5; ++finger)
      for (int j = 0; j < 4; ++j) {
        int a = j ? finger * 4 + j : 0, b = finger * 4 + j + 1;
        V d = points[b] - points[a];
        f.directions.row(e++) = d / std::max(d.norm(), 1e-12);
      }
    int P = parts[t].object_parts.size();
    need(P > 0 && parts[t].object_planes.size() % P == 0 &&
             int(widths.size()) == P,
         "interaction mesh: part/width shape mismatch");
    int H = parts[t].object_planes.size() / P;
    need(H > 0, "interaction mesh: zero planes");
    int pad = 1;
    while (pad < P)
      pad *= 2;
    f.planes.resize(pad,
                    std::vector<DexterousHandPlane>(H, {V::Zero(), -1000}));
    f.widths.resize(pad, std::vector<double>(H, inf));
    f.part_valid.resize(pad, false);
    for (int p = 0; p < P; ++p) {
      need(int(widths[p].size()) == H,
           "interaction mesh: plane width shape mismatch");
      f.part_valid[p] = parts[t].object_parts[p] > 0;
      f.widths[p] = widths[p];
      for (int h = 0; h < H; ++h) {
        const auto &w = parts[t].object_planes[p * H + h];
        if (part_trace) {
          need(int(part_trace->reduced.size()) == P &&
                   int(part_trace->body_ids.size()) == P,
               "interaction mesh: part provenance count");
          int bi = part_trace->body_ids[p];
          need(bi >= 0 && bi < int(bodies.size()),
               "interaction mesh: part body index");
          if (h >= int(part_trace->reduced[p].planes.size()))
            continue;
          const auto &pl = part_trace->reduced[p].planes[h];
          auto body = body_pose(bodies[bi], t);
          V nw = body.topLeftCorner<3, 3>() * pl.normal;
          f.planes[p][h] = {
              f.palm_rotation.transpose() * nw,
              pl.offset <= -1000 + 1e-9
                  ? -1000
                  : pl.offset +
                        nw.dot(f.palm_origin - body.topRightCorner<3, 1>())};
          continue;
        }
        f.planes[p][h] = {f.palm_rotation.transpose() * w.normal,
                          w.normal.isZero(0) && w.offset <= -1000 + 1e-9
                              ? -1000
                              : w.offset + w.normal.dot(f.palm_origin)};
      }
    }
    f.smooth_weight = s.smooth_weight * std::pow(s.reference_fps / fps, 2);
  }
  return out;
}
InteractionMeshResult InteractionMeshRetargeter::retarget(
    const std::vector<InteractionKeypoints> &kp,
    const std::vector<HandObjectBody> &bodies,
    const std::vector<DexterousHandFrame> &parts,
    const std::vector<std::vector<double>> &widths, double fps,
    const HandObjectPartsTrace *part_trace) const {
  InteractionMeshResult result;
  using Clock=std::chrono::steady_clock;
  auto start=Clock::now();
  auto frames = frame_data(kp, bodies, parts, widths, fps,
                           &result.object_points_local, part_trace);
  result.topology_seconds=std::chrono::duration<double>(Clock::now()-start).count();
  start=Clock::now();
  const auto &s = settings_;
  const auto &robot = model_.robot();
  const auto &geo = model_.geometry();
  int n = robot.nv(), nj = n - 6;
  Eigen::VectorXd lo(n), hi(n), wrist = Eigen::VectorXd::Zero(n);
  lo.head<3>().setConstant(-s.wrist_t_limit);
  hi.head<3>().setConstant(s.wrist_t_limit);
  lo.segment<3>(3).setConstant(-s.wrist_r_limit);
  hi.segment<3>(3).setConstant(s.wrist_r_limit);
  lo.tail(nj) = robot.lower_limits().tail(nj);
  hi.tail(nj) = robot.upper_limits().tail(nj);
  wrist.head<3>().setConstant(s.wrist_t_weight);
  wrist.segment<3>(3).setConstant(s.wrist_r_weight);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(n).cwiseMax(lo).cwiseMin(hi);
  result.q_solver.resize(kp.size(), n);
  struct Row {
    Eigen::RowVectorXd G;
    double h;
  };
  for (size_t t = 0; t < frames.size(); ++t) {
    const auto &f = frames[t];
    Eigen::VectorXd prev = q;
    double penetration = 0;
    auto loop = [&](int max_it, double wb, double wl, bool self) {
      penetration = 0;
      int it = 0;
      for (; it < max_it; ++it) {
        Eigen::Matrix3d R = euler(q.segment<3>(3));
        Eigen::Vector4d quat = quaternion(R);
        Eigen::VectorXd x(n + 1);
        x.head<3>() = q.head<3>();
        x.segment<4>(3) = quat;
        x.tail(nj) = q.tail(nj);
        auto pose = robot.forward_with_root_quaternion(x, quaternion(R, true));
        M B = M::Identity(n, n);
        double cx = std::cos(q[3]), sx = std::sin(q[3]), cy = std::cos(q[4]),
               sy = std::sin(q[4]);
        Eigen::Matrix3d axes;
        axes << 1, 0, sy, 0, cx, -sx * cy, 0, sx, cx * cy;
        B.block<3, 3>(3, 3) = frame_product(R.transpose(), axes);
        auto jac_world = [&](const std::string &name, const V &world) -> M {
          std::string body = name;
          for (;;) {
            auto found =
                std::find_if(robot.joints().begin(), robot.joints().end(),
                             [&](const auto &j) { return j.child == body; });
            if (found == robot.joints().end() ||
                found->type != RobotJoint::Fixed)
              break;
            body = found->parent;
          }
          M J0 = robot.jacobian(pose, body);
          M Jv = frame_product(J0.topRows(3), B),
            Jw = frame_product(J0.bottomRows(3), B);

          V off = world - pose.links.at(body).topRightCorner<3, 1>();
          Eigen::Matrix3d S;
          S << 0, -off[2], off[1], off[2], 0, -off[0], -off[1], off[0], 0;
          return Jv - frame_product(S, Jw);
        };
        auto jac = [&](const std::string &name, const V &p) -> M {
          return jac_world(name, solver_point(pose.links.at(name), p));
        };
        M K(21, 3), Jb(60, n);
        Eigen::VectorXd rb(60);
        std::array<M, 21> J;
        for (int k = 0; k < 21; ++k) {
          K.row(k) = pose.links.at(map_.links[k]).topRightCorner<3, 1>();
          J[k] = jac(map_.links[k], V::Zero());
        }
        int edge = 0;
        for (int finger = 0; finger < 5; ++finger)
          for (int j = 0; j < 4; ++j) {
            int a = j ? finger * 4 + j : 0, b = finger * 4 + j + 1;
            V e =
                frame_product3((K.row(b) - K.row(a)).eval(), pose.root_rotation)
                    .transpose();
            M Je = frame_product3((J[b] - J[a]).transpose(), pose.root_rotation)
                       .transpose();
            Je.leftCols(6).setZero();
            double norm = std::sqrt(
                std::fma(e[2], e[2], std::fma(e[0], e[0], e[1] * e[1])) +
                1e-24);
            V d = e / norm;
            M projection = frame_product(d.transpose(), Je);
            for (int ax = 0; ax < 3; ++ax)
              for (int j = 0; j < n; ++j)
                Jb(3 * edge + ax, j) =
                    (std::fma(-d[ax], projection(0, j), Je(ax, j)) / norm) *
                    (1 / std::sqrt(20.));
            rb.segment<3>(3 * edge) =
                (d - V(f.directions.row(edge))) * (1 / std::sqrt(20.));
            ++edge;
          }
        M weighted = wb * Jb.transpose();
        M H = frame_product(weighted, Jb);
        Eigen::VectorXd c(n);
        for (int j = 0; j < n; ++j) {
          // Original weighted bone reduction: 16 accumulators, then a
          // four-lane tail seeded by the first 48 rows.
          double sums[16] = {};
          for (int k = 0; k < 48; ++k)
            sums[k % 16] = std::fma(weighted(j, k), rb[k], sums[k % 16]);
          double v[4];
          for (int i = 0; i < 4; ++i)
            v[i] = ((sums[i + 4] + sums[i]) + sums[i + 8]) + sums[i + 12];
          double tail[4] = {(v[0] + v[2]) + (v[1] + v[3]), 0, 0, 0};
          for (int k = 48; k < 60; ++k)
            tail[k % 4] = std::fma(weighted(j, k), rb[k], tail[k % 4]);
          c[j] = (tail[0] + tail[2]) + (tail[1] + tail[3]);
        }
        M residual = frame_product(f.AtA, K) + f.AtC;
        M Jflat(63, n), AJ(63, n);
        Eigen::VectorXd rflat(63);
        for (int d = 0; d < 3; ++d) {
          M Jk(21, n);
          for (int k = 0; k < 21; ++k)
            Jk.row(k) = J[k].row(d);
          Jflat.middleRows(21 * d, 21) = Jk;
          AJ.middleRows(21 * d, 21) = frame_product(f.AtA, Jk);
          rflat.segment(21 * d, 21) = residual.col(d);
        }
        M Hl = frame_product(Jflat.transpose(), AJ);
        Eigen::VectorXd cl = frame_product(Jflat.transpose(), rflat);
        for (int i = 0; i < n; ++i) {
          for (int j = 0; j < n; ++j)
            H(i, j) = std::fma(wl, Hl(i, j), H(i, j));
          H(i, i) += f.smooth_weight + wrist[i] + 1e-12;
          c[i] = std::fma(wl, cl[i], c[i]);
          c[i] = std::fma(f.smooth_weight, q[i] - prev[i], c[i]);
          c[i] = std::fma(wrist[i], q[i], c[i]);
        }
        struct Witness {
          int link, sample;
          V normal;
          double value, bound;
        };
        std::vector<Witness> witness;
        bool near = false;
        int P = f.planes.size(), pick = std::min(s.parts_per_link, P);
        int ncl = s.cluster_size > 0
                      ? std::min(s.clusters_checked, max_clusters_)
                      : 0;
        int Mrows = s.rows_per_part;
        for (size_t l = 0; l < collision_.size(); ++l) {
          const auto &col = collision_[l];
          const auto &T = pose.links.at(geo.link_names[col.link]);
          V cw = solver_point(T, col.center);
          std::vector<double> bounds(P);
          std::vector<int> center_plane(P);
          for (int p = 0; p < P; ++p) {
            double v = -inf;
            int best = 0;
            for (size_t h = 0; h < f.planes[p].size(); ++h) {
              const auto &pl = f.planes[p][h];
              double z = pl.normal.dot(cw) + pl.offset;
              if (z > v) {
                v = z;
                best = h;
              }
            }
            bounds[p] = f.part_valid[p] ? v - col.radius : inf;
            center_plane[p] = best;
          }
          auto selected = order(bounds);
          for (int k = 0; k < pick; ++k) {
            int p = selected[k];
            near |= bounds[p] < s.pen_query;
            std::vector<int> candidates;
            std::vector<bool> valid;
            if (ncl > 0) {
              std::vector<double> cb(max_clusters_, inf);
              for (size_t cl = 0; cl < col.clusters.size(); ++cl) {
                const auto &cluster = col.clusters[cl];
                V center = solver_point(T, cluster.center);
                double v = -inf;
                for (const auto &pl : f.planes[p])
                  v = std::max(v, pl.normal.dot(center) + pl.offset);
                cb[cl] = v - cluster.radius;
              }
              auto co = order(cb);
              for (int cl = 0; cl < ncl; ++cl) {
                int id = co[cl];
                for (int g = 0; g < std::max(s.cluster_size, 1); ++g) {
                  bool ok = id < int(col.clusters.size()) &&
                            g < int(col.clusters[id].members.size());
                  int sample = ok ? col.clusters[id].members[g]
                                  : (id < int(col.clusters.size())
                                         ? col.clusters[id].members[0]
                                         : 0);
                  candidates.push_back(sample);
                  valid.push_back(ok);
                }
              }
            } else
              for (int i = 0; i < s.samples_per_link; ++i) {
                candidates.push_back(i < int(col.points.size()) ? i : 0);
                valid.push_back(i < int(col.points.size()));
              }
            std::vector<double> values;
            std::vector<int> planes;
            for (size_t z = 0; z < candidates.size(); ++z) {
              V pos = solver_point(T, col.points[candidates[z]]);
              double v = -inf;
              int hmax = 0;
              for (size_t h = 0; h < f.planes[p].size(); ++h) {
                const auto &pl = f.planes[p][h];
                double v0 =
                    sample_plane_value(pl.normal, pos, pl.offset, ncl > 0);
                if (v0 > v) {
                  v = v0;
                  hmax = h;
                }
              }
              int hc = center_plane[p];
              bool outside =
                  f.planes[p][hc].normal.dot(cw) + f.planes[p][hc].offset > 0;
              if (s.exit_plane_depth > 0 &&
                  -v > s.exit_plane_depth * f.widths[p][hmax] && outside) {
                hmax = hc;
                v = sample_plane_value(f.planes[p][hc].normal, pos,
                                       f.planes[p][hc].offset, ncl > 0);
              }
              values.push_back(valid[z] ? v : inf);
              planes.push_back(hmax);
            }
            for (int r = 0; r < Mrows; ++r) {
              int id = std::min_element(values.begin(), values.end()) -
                       values.begin();
              witness.push_back({int(l), candidates[id],
                                 f.planes[p][planes[id]].normal, values[id],
                                 bounds[p]});
              values[id] = inf;
            }
          }
        }
        std::vector<Row> rows;
        penetration = -inf;
        if (near) {
          std::vector<double> hs;
          for (const auto &w : witness) {
            bool ok = w.bound < s.pen_query && w.value < s.pen_query;
            hs.push_back(ok ? w.value + s.pen_tolerance : 1);
            if (ok)
              penetration = std::max(penetration, -w.value);
          }
          auto ids = order(hs);
          int keep = s.max_pen_rows > 0
                         ? std::min(int(ids.size()), s.max_pen_rows)
                         : ids.size();
          if (keep == int(ids.size()))
            std::iota(ids.begin(), ids.end(), 0);
          for (int i = 0; i < keep; ++i) {
            int id = ids[i];
            const auto &w = witness[id];
            const auto &col = collision_[w.link];
            Eigen::RowVectorXd G = Eigen::RowVectorXd::Zero(n);
            if (w.bound < s.pen_query && w.value < s.pen_query)
              G = -frame_product(
                  w.normal.transpose(),
                  jac(geo.link_names[col.link], col.points[w.sample]));
            rows.push_back({G, hs[id]});
          }
        }
        // Capped self-row selection materializes closest points; keeping
        // all rows permits fusion of the third interpolation coordinate.
        int pair_index = 0;
        std::vector<Row> selfrows;
        std::vector<double> selfh;
        for (const auto &pair : geo.self_pairs) {
          const auto &a = geo.capsules.at(pair[0]);
          const auto &b = geo.capsules.at(pair[1]);
          const auto &Ta = pose.links.at(geo.link_names[a.link]);
          const auto &Tb = pose.links.at(geo.link_names[b.link]);
          V a0 = solver_point(Ta, a.p0), a1 = solver_point(Ta, a.p1),
            b0 = solver_point(Tb, b.p0), b1 = solver_point(Tb, b.p1);
          auto [sa, tb] = segments(
              a0, a1, b0, b1, pair_index >= int(geo.self_pairs.size() / 4) * 4);
          V pa, pb;
          for (int i = 0; i < 3; ++i) {
            pa[i] =
                (i == 2 && pair_index < int(geo.self_pairs.size() / 4) * 4 &&
                 s.max_self_rows > 0 &&
                 s.max_self_rows < int(geo.self_pairs.size()))
                    ? sa * (a1[i] - a0[i]) + a0[i]
                    : std::fma(sa, a1[i] - a0[i], a0[i]);
            pb[i] =
                (i == 2 && pair_index < int(geo.self_pairs.size() / 4) * 4 &&
                 s.max_self_rows > 0 &&
                 s.max_self_rows < int(geo.self_pairs.size()))
                    ? tb * (b1[i] - b0[i]) + b0[i]
                    : std::fma(tb, b1[i] - b0[i], b0[i]);
          }
          V diff = pa - pb;
          double dist = std::sqrt(
                     std::fma(diff[2], diff[2],
                              std::fma(diff[0], diff[0], diff[1] * diff[1])) +
                     1e-24),
                 phi = dist - (a.radius + b.radius) - 2 * s.self_margin;
          bool ok = self && phi < s.self_band;
          double h = ok ? phi + s.self_tolerance : 1;
          Eigen::RowVectorXd G = Eigen::RowVectorXd::Zero(n);
          if (ok)
            G = -frame_product((diff / dist).transpose(),
                               (jac_world(geo.link_names[a.link], pa) -
                                jac_world(geo.link_names[b.link], pb))
                                   .eval());
          ++pair_index;
          selfrows.push_back({G, h});
          selfh.push_back(h);
        }
        auto ids = order(selfh);
        int keep = s.max_self_rows > 0
                       ? std::min(int(ids.size()), s.max_self_rows)
                       : ids.size();
        if (keep == int(ids.size()))
          std::iota(ids.begin(), ids.end(), 0);
        for (int i = 0; i < keep; ++i)
          rows.push_back(selfrows[ids[i]]);
        Eigen::VectorXd lb = (lo - q).cwiseMax(-s.step_size),
                        ub = (hi - q).cwiseMin(s.step_size);
        Qp qp;
        qp.P = H;
        qp.c = c;
        qp.A = M(0, n);
        qp.b = Eigen::VectorXd(0);
        qp.G = M::Zero(rows.size() + 2 * n, n);
        qp.h.resize(rows.size() + 2 * n);
        qp.penalty =
            Eigen::VectorXd::Constant(rows.size() + 2 * n, s.row_penalty);
        for (size_t i = 0; i < rows.size(); ++i) {
          qp.G.row(i) = rows[i].G;
          qp.h[i] = rows[i].h;
        }
        qp.G.middleRows(rows.size(), n).setIdentity();
        qp.G.bottomRows(n) = -M::Identity(n, n);
        qp.h.segment(rows.size(), n) = ub;
        qp.h.tail(n) = -lb;
        qp.penalty.tail(2 * n).setConstant(1000 * s.row_penalty);
        QpOptions options;
        options.eps_abs = s.qp_tol;
        options.target_kappa = 0;
        Eigen::VectorXd dq =
            solve_qp(qp, {}, options).tight.x.cwiseMax(lb).cwiseMin(ub);
        Eigen::VectorXd next = (q + dq).cwiseMax(lo).cwiseMin(hi);
        double change = (next - q).norm();
        q = next;
        if (change < s.convergence) {
          ++it;
          break;
        }
      }
      return it;
    };
    result.stage1_iterations.push_back(loop(
        t ? s.warmup_iters : s.warmup_iters_first, s.warmup_weight, 0, false));
    result.stage2_iterations.push_back(loop(t ? s.iters : s.iters_first,
                                            s.pose_prior_weight,
                                            s.laplacian_weight, true));
    result.penetration_mm.push_back(penetration * 1000);
    result.q_solver.row(t) = q;
    result.palm_rotation.push_back(f.palm_rotation);
    result.palm_origin.push_back(f.palm_origin);
  }
  result.scan_seconds=std::chrono::duration<double>(Clock::now()-start).count();
  start=Clock::now();
  result.q_raw = result.q_solver;
  constexpr double pi = 3.14159265358979323846;
  for (size_t t = 0; t < frames.size(); ++t) {
    const auto &f = frames[t];
    V tr = result.q_solver.row(t).head<3>();
    V e = result.q_solver.row(t).segment<3>(3);
    result.q_raw.row(t).head<3>() =
        f.palm_origin +
        V((f.palm_rotation.col(0) * tr[0] + f.palm_rotation.col(2) * tr[2]) +
          f.palm_rotation.col(1) * tr[1]);
    Eigen::Vector4d quat = scipy_orthogonal_quaternion(
        output_product(f.palm_rotation, output_euler(e)));
    if (quat[0] < 0 ||
        (quat[0] == 0 &&
         (quat[1] < 0 ||
          (quat[1] == 0 && (quat[2] < 0 || (quat[2] == 0 && quat[3] < 0))))))
      quat = -quat;
    double qnorm = detail::scipy_norm3(quat[1], quat[2], quat[3]);
    double angle = 2 * std::atan2(qnorm, quat[0]);
    double scale = angle <= 1e-3
                       ? 2 + angle * angle / 12 + 7 * std::pow(angle, 4) / 2880
                       : angle / std::sin(angle / 2);
    V w = quat.tail<3>() * scale;
    double norm = std::sqrt(geometry_backend::dot3(w, w));
    if (t && norm > 1e-9) {
      V u = w / norm;
      double k = std::nearbyint(
          (geometry_backend::dot3(u, V(result.q_raw.row(t - 1).segment<3>(3))) -
           norm) /
          (2 * pi));
      w = u * (norm + 2 * pi * k);
    }
    result.q_raw.row(t).segment<3>(3) = w;
  }
  int T = frames.size(), win = std::min(s.output_sg_window, T % 2 ? T : T - 1);
  result.q =
      win > s.output_sg_order
          ? dexterous::savgol_filter(result.q_raw, win, s.output_sg_order)
          : result.q_raw;
  result.filter_seconds=std::chrono::duration<double>(Clock::now()-start).count();
  return result;
}
} // namespace htmr::emr
