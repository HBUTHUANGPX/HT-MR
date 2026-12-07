#include "head_avoidance.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include "numpy_gaussian.hpp"
#include "numpy_math.hpp"
#include "object_geometry.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <libqhull_r/qhull_ra.h>
#include <memory>
#include <mujoco/mujoco.h>
#include <numeric>
#include <set>
#if HTMR_HOI_ILP64
using BI = int64_t;
#else
using BI = int;
#endif
extern "C" void HTMR_HOI_GEMM(int, int, int, BI, BI, BI, double, const double *, BI, const double *,
                              BI, double, double *, BI);
extern "C" void HTMR_HOI_GEMV(int, int, BI, BI, double, const double *, BI, const double *, BI,
                              double, double *, BI);
extern "C" double HTMR_HOI_DDOT(BI, const double *, BI, const double *, BI);
namespace htmr::emr::hoi {
namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
const std::array<std::string, 10> head_names = {"head",      "left_eye", "right_eye", "jaw",
                                                "nose",      "crown",    "back",      "left_ear",
                                                "right_ear", "chin"};
void need(bool ok, const char *msg) {
  if (!ok)
    throw std::invalid_argument(msg);
}
double norm(const Vec3 &v) { return std::sqrt((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]); }
double dot(const Vec3 &a, const Vec3 &b) { return (a[0] * b[0] + a[2] * b[2]) + a[1] * b[1]; }
Vec3 head_unit(const Vec3 &v, double floor = 1e-9) { return v / std::max(norm(v), floor); }
Vec3 mean(std::span<const Vec3> p) {
  need(!p.empty(), "head: empty points");
  Vec3 out = Vec3::Zero();
  for (const auto &v : p)
    out += v;
  return out / double(p.size());
}
Vec3 mv(const Mat3 &r, const Vec3 &v) {
  Vec3 out;
  for (int i = 0; i < 3; ++i)
    out[i] = detail::numpy_einsum3(r(i, 0), r(i, 1), r(i, 2), v[0], v[1], v[2]);
  return out;
}
Vec3 mtv(const Mat3 &r, const Vec3 &v) {
  Vec3 out;
  for (int i = 0; i < 3; ++i)
    out[i] = (r(0, i) * v[0] + r(1, i) * v[1]) + r(2, i) * v[2];
  return out;
}
Vec3 pos(const Pose &p) { return p.block<3, 1>(0, 3); }
Mat3 rot(const Pose &p) { return p.block<3, 3>(0, 0); }
Matrix mat(std::span<const Vec3> p) {
  Matrix m(p.size(), 3);
  for (size_t i = 0; i < p.size(); ++i)
    m.row(i) = p[i];
  return m;
}
Points points(const Matrix &m) {
  Points p(m.rows());
  for (int i = 0; i < m.rows(); ++i)
    p[i] = m.row(i);
  return p;
}
Points smooth(std::span<const Vec3> p, double sigma) {
  return sigma > 0 ? points(numpy_gaussian_filter(mat(p), sigma)) : Points(p.begin(), p.end());
}
Vector envelope(const Vector &v) {
  Matrix m(v.size(), 1);
  for (int t = 0; t < v.size(); ++t) {
    double x = -inf;
    for (int k = -3; k <= 3; ++k)
      x = std::max(x, v[std::clamp(t + k, 0, int(v.size()) - 1)]);
    m(t, 0) = x;
  }
  m = numpy_gaussian_filter(m, 2);
  Vector out(v.size());
  for (int t = 0; t < v.size(); ++t)
    out[t] = std::max(m(t, 0), v[t]);
  return out;
}
Points add(std::span<const Vec3> a, std::span<const Vec3> b) {
  need(a.size() == b.size(), "head: frame count");
  Points o(a.size());
  for (size_t i = 0; i < a.size(); ++i)
    o[i] = a[i] + b[i];
  return o;
}
Matrix gemm(const Matrix &a, const Matrix &b) {
  need(a.cols() == b.rows(), "head: gemm dimensions");
  using RowMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  RowMatrix ar = a, br = b, c = RowMatrix::Zero(a.rows(), b.cols());
  if (c.size())
    HTMR_HOI_GEMM(101, 111, 111, a.rows(), b.cols(), a.cols(), 1, ar.data(), ar.cols(), br.data(),
                  br.cols(), 0, c.data(), c.cols());
  return c;
}
// Match NumPy's contiguous pairwise summation, including small and block cases.
double sum(const double *p, size_t n) {
  if (n < 8) {
    double r = -0.;
    for (size_t i = 0; i < n; ++i)
      r += p[i];
    return r;
  }
  if (n <= 128) {
    double r[8];
    for (int i = 0; i < 8; ++i)
      r[i] = p[i];
    size_t i = 8;
    for (; i + 7 < n; i += 8)
      for (int j = 0; j < 8; ++j)
        r[j] += p[i + j];
    double out = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; ++i)
      out += p[i];
    return out;
  }
  size_t half = (n / 2) / 8 * 8;
  return sum(p, half) + sum(p + half, n - half);
}
double median(std::vector<double> v) {
  if (v.empty())
    return 0;
  std::sort(v.begin(), v.end());
  size_t n = v.size();
  return n % 2 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}
Points farthest(std::span<const Vec3> p, int n, bool centered = false) {
  if (n <= 0 || size_t(n) >= p.size())
    return Points(p.begin(), p.end());
  size_t first = 0;
  auto c = mean(p);
  if (centered) {
    double best = -1;
    for (size_t i = 0; i < p.size(); ++i)
      if (double d = norm(p[i] - c); d > best) {
        best = d;
        first = i;
      }
  }
  Points out{p[first]};
  std::vector<double> d(p.size());
  for (size_t i = 0; i < p.size(); ++i)
    d[i] = norm(p[i] - p[first]);
  while (int(out.size()) < n) {
    size_t k = std::max_element(d.begin(), d.end()) - d.begin();
    out.push_back(p[k]);
    for (size_t i = 0; i < p.size(); ++i)
      d[i] = std::min(d[i], norm(p[i] - p[k]));
  }
  return out;
}
struct Qh {
  qhT state{};
  FILE *errors = std::tmpfile();
  std::vector<double> coords;
  Qh(std::span<const Vec3> p, bool delaunay) {
    need(errors, "head: qhull error stream");
    for (const auto &v : p) {
      need(v.allFinite(), "head: nonfinite mesh");
      for (double x : v)
        coords.push_back(x);
    }
    qh_zero(&state, errors);
    char hull[] = "qhull i Qt", del[] = "qhull d Qbb Qc Qz Q12 Qt";
    if (qh_new_qhull(&state, 3, p.size(), coords.data(), False, delaunay ? del : hull, nullptr,
                     errors)) {
      qh_freeqhull(&state, !qh_ALL);
      int a, b;
      qh_memfreeshort(&state, &a, &b);
      std::fclose(errors);
      errors = nullptr;
      throw std::runtime_error("head: Qhull failed (degenerate geometry)");
    }
  }
  ~Qh() {
    if (errors) {
      qh_freeqhull(&state, !qh_ALL);
      int a, b;
      qh_memfreeshort(&state, &a, &b);
      std::fclose(errors);
    }
  }
};
RawMesh slice(const RawMesh &m, double z, int normal) {
  RawMesh out;
  out.vertices = m.vertices;
  std::vector<Eigen::Vector4i> quads;
  std::vector<Eigen::Vector3i> tris;
  struct Cut {
    Eigen::Vector3i f, s;
    Vec3 ip[3];
  };
  std::vector<Cut> qs, ts;
  for (auto f : m.faces) {
    Eigen::Vector3i s;
    int ss = 0, as = 0;
    for (int i = 0; i < 3; ++i) {
      need(f[i] >= 0 && size_t(f[i]) < m.vertices.size(), "head: mesh face index");
      double d = normal * (m.vertices[f[i]][2] - z);
      s[i] = d < -1e-8 ? 1 : d > 1e-8 ? -1 : 0;
      ss += s[i];
      as += std::abs(s[i]);
    }
    bool inside = ss == -as;
    if (as == 0) {
      auto n = (m.vertices[f[1]] - m.vertices[f[0]]).cross(m.vertices[f[2]] - m.vertices[f[0]]);
      inside = n.norm() > 1e-13 && normal * n[2] < 0;
    }
    if (inside)
      out.faces.push_back(f);
    if (as >= 2 && std::abs(ss) <= 1) {
      Cut c;
      c.f = f;
      c.s = s;
      for (int i = 0; i < 3; ++i) {
        Vec3 o = m.vertices[f[i]], d = m.vertices[f[(i + 1) % 3]] - o;
        double den = normal * d[2];
        if (den == 0)
          den = 1e-12;
        double t = normal * (z - o[2]) / den;
        if (s[i] == 0)
          t = 0;
        if (s[(i + 1) % 3] == 0)
          t = 1;
        c.ip[i] = t * d + o;
      }
      if (ss < 0)
        qs.push_back(c);
      else
        ts.push_back(c);
    }
  }
  for (const auto &c : qs) {
    int i = 0;
    while (c.s[i] != 1)
      ++i;
    int k = out.vertices.size();
    out.vertices.push_back(c.ip[(i + 2) % 3]);
    out.vertices.push_back(c.ip[i]);
    quads.push_back({c.f[(i + 1) % 3], c.f[(i + 2) % 3], k, k + 1});
  }
  for (const auto &q : quads)
    out.faces.push_back({q[0], q[1], q[2]});
  for (const auto &q : quads)
    out.faces.push_back({q[2], q[3], q[0]});
  for (const auto &c : ts) {
    int i = 0;
    while (c.s[i] != -1)
      ++i;
    int k = out.vertices.size();
    out.vertices.push_back(c.ip[i]);
    out.vertices.push_back(c.ip[(i + 2) % 3]);
    out.faces.push_back({c.f[i], k, k + 1});
  }
  std::vector<int> used(out.vertices.size());
  for (auto f : out.faces)
    for (int i : f)
      used[i] = 1;
  Points v;
  for (size_t i = 0; i < used.size(); ++i)
    if (used[i]) {
      used[i] = v.size();
      v.push_back(out.vertices[i]);
    }
  for (auto &f : out.faces)
    for (int &i : f)
      i = used[i];
  out.vertices = std::move(v);
  return out;
}
struct PairGap {
  size_t frame;
  Matrix gaps, normals;
  Mat3 object_rotation;
  Matrix object_planes;
};
std::vector<HeadHull> object_hulls(const ObjectClip &clip, const HeadObjectGeometry &g,
                                   const HeadAvoidanceOptions &o, std::vector<size_t> &parts) {
  std::vector<HeadHull> out;
  for (size_t j = 0; j < clip.parts.size(); ++j) {
    std::vector<Points> ps;
    if (!g.open_cavity && j < g.decomposition.size()) {
      for (const auto &p : g.decomposition[j])
        if (p.size() >= 4) {
          Vec3 lo = p[0], hi = p[0];
          for (const auto &v : p) {
            lo = lo.cwiseMin(v);
            hi = hi.cwiseMax(v);
          }
          if ((hi - lo).minCoeff() > 1e-6)
            ps.push_back(p);
        }
    }
    if (ps.empty())
      ps.push_back(clip.parts[j].support_vertices);
    for (const auto &p : ps) {
      auto h = head_convex_hull(p);
      out.push_back(head_convex_hull(farthest(h.points, o.head_hull_points, true)));
      parts.push_back(j);
    }
  }
  return out;
}
// Original cheap two-face separation gate, evaluated as a frame batch. The
// 1 nm margin is part of the original algorithm, not a relaxed comparison.
std::vector<unsigned char> separated(const HeadHull &h, const HeadHull &o,
                                     const std::vector<Pose> &torso,
                                     const std::vector<Pose> &object, std::span<const Vec3> delta,
                                     std::span<const size_t> idx, std::span<const Vec3> direction,
                                     double clear) {
  Points hd, od;
  for (size_t a = 0; a < idx.size(); ++a) {
    auto t = idx[a];
    hd.push_back(mtv(rot(torso[t]), direction[a]));
    od.push_back(mtv(rot(object[t]), -direction[a]));
  }
  Matrix hk = gemm(mat(hd), h.planes.leftCols(3).transpose()),
         ok = gemm(mat(od), o.planes.leftCols(3).transpose());
  Points nk, mw, local_n, local_m;
  std::vector<int> hn, on;
  for (size_t a = 0; a < idx.size(); ++a) {
    Eigen::Index k, m;
    hk.row(a).maxCoeff(&k);
    ok.row(a).maxCoeff(&m);
    hn.push_back(k);
    on.push_back(m);
    auto t = idx[a];
    nk.push_back(mv(rot(torso[t]), h.planes.block<1, 3>(k, 0).transpose()));
    mw.push_back(mv(rot(object[t]), o.planes.block<1, 3>(m, 0).transpose()));
    local_n.push_back(mtv(rot(object[t]), nk.back()));
    local_m.push_back(mtv(rot(torso[t]), mw.back()));
  }
  Matrix g1 = gemm(mat(local_n), mat(o.points).transpose()),
         g2 = gemm(mat(local_m), mat(h.points).transpose());
  std::vector<unsigned char> out(idx.size());
  for (size_t a = 0; a < idx.size(); ++a) {
    auto t = idx[a];
    Vec3 diff = (pos(object[t]) + delta[t]) - pos(torso[t]);
    double a1 = (g1.row(a).minCoeff() + dot(nk[a], diff)) + h.planes(hn[a], 3);
    double a2 = (g2.row(a).minCoeff() + dot(mw[a], -diff)) + o.planes(on[a], 3);
    out[a] = std::max(a1, a2) >= clear + 1e-9;
  }
  return out;
}
std::vector<PairGap> tables(const RobotHeadGeometry &head, const HeadAvoidanceOptions &o,
                            const ObjectClip &clip, const HeadObjectGeometry &geom,
                            const HeadRobotFrames &r, std::span<const Vec3> delta,
                            std::span<const unsigned char> mask) {
  const size_t T = clip.object_poses.size();
  need(r.torso.size() == T && delta.size() == T && mask.size() == T, "head: frame shapes");
  for (const auto &p : clip.parts)
    need(p.poses.size() == T, "head: part frames");
  std::vector<size_t> ids;
  auto hulls = object_hulls(clip, geom, o, ids);
  std::vector<PairGap> out;
  const auto pieces = head.pieces.empty() ? std::vector<HeadHull>{head.hull} : head.pieces;
  for (const auto &h : pieces) {
    Vec3 hc = mean(h.points);
    double hr = 0;
    for (const auto &p : h.points)
      hr = std::max(hr, norm(p - hc));
    for (size_t j = 0; j < hulls.size(); ++j) {
      const auto &oh = hulls[j];
      auto oc = mean(oh.points);
      double radius = 0;
      for (const auto &p : oh.points)
        radius = std::max(radius, norm(p - oc));
      std::vector<size_t> near;
      Points direction;
      for (size_t t = 0; t < T; ++t)
        if (mask[t]) { /* Pp is moved before transforming the local centre in the original. */
          Vec3 d = (mv(rot(clip.parts[ids[j]].poses[t]), oc) +
                    (pos(clip.parts[ids[j]].poses[t]) + delta[t])) -
                   (mv(rot(r.torso[t]), hc) + pos(r.torso[t]));
          if (norm(d) < hr + radius + o.head_clearance_m) {
            near.push_back(t);
            direction.push_back(d);
          }
        }
      auto skip = separated(h, oh, r.torso, clip.parts[ids[j]].poses, delta, near, direction,
                            o.head_clearance_m);
      for (size_t ni = 0; ni < near.size(); ++ni)
        if (!skip[ni]) {
          size_t t = near[ni];
          const auto &torso = r.torso[t];
          const auto &opose = clip.parts[ids[j]].poses[t];
          Mat3 Rt = rot(torso), R = rot(opose);
          Vec3 pt = pos(torso), p = pos(opose) + delta[t];
          if (norm((mv(R, oc) + p) - (mv(Rt, hc) + pt)) >= hr + radius + o.head_clearance_m)
            continue;
          Points hw, ow, nw, hl;
          for (const auto &v : h.points)
            hw.push_back(mv(Rt, v) + pt);
          for (const auto &v : oh.points)
            ow.push_back(mv(R, v) + p);
          for (int k = 0; k < h.planes.rows(); ++k)
            nw.push_back(mv(Rt, h.planes.block<1, 3>(k, 0).transpose()));
          for (const auto &v : hw)
            hl.push_back(mtv(R, v - p));
          auto a1 = gemm(mat(nw), mat(ow).transpose()),
               a2 = gemm(oh.planes.leftCols(3), mat(hl).transpose());
          PairGap pg;
          pg.frame = t;
          pg.gaps.resize(nw.size() + oh.planes.rows(), 1);
          pg.normals = mat(nw);
          pg.object_rotation = R;
          pg.object_planes = oh.planes;
          for (size_t k = 0; k < nw.size(); ++k)
            pg.gaps(k, 0) = a1.row(k).minCoeff() + (h.planes(k, 3) - dot(nw[k], pt));
          for (int k = 0; k < a2.rows(); ++k)
            pg.gaps(nw.size() + k, 0) = a2.row(k).minCoeff() + oh.planes(k, 3);
          out.push_back(std::move(pg));
        }
    }
  }
  return out;
}
Vector push_along(const std::vector<PairGap> &tab, std::span<const Vec3> u, size_t T, double clear,
                  std::span<const unsigned char> mask = {}) {
  Vector out = Vector::Zero(T);
  for (const auto &p : tab) {
    size_t t = p.frame;
    if (!mask.empty() && !mask[t])
      continue;
    double best = inf;
    int n = p.normals.rows();
    for (int i = 0; i < p.gaps.rows(); ++i) {
      double rate;
      if (i < n)
        rate = dot(p.normals.row(i).transpose(), u[t]);
      else {
        Vec3 m = p.object_planes.block<1, 3>(i - n, 0).transpose();
        rate = 0;
        for (int k = 0; k < 3; ++k)
          for (int l = 0; l < 3; ++l)
            rate += m[l] * p.object_rotation(k, l) * u[t][k];
        rate = -rate;
      }
      double a = p.gaps(i, 0);
      double req = a >= clear ? 0 : rate > 1e-9 ? (clear - a) / std::max(rate, 1e-9) : inf;
      best = std::min(best, req);
    }
    out[t] = std::max(out[t], std::min(best, .25));
  }
  return out;
}
Points radial(const ObjectClip &clip, std::span<const Vec3> delta, std::span<const Vec3> centers) {
  Points u(delta.size());
  for (size_t t = 0; t < u.size(); ++t)
    u[t] = head_unit(pos(clip.object_poses[t]) + delta[t] - centers[t]);
  return u;
}
Vec3 rotvec(const Mat3 &r) {
  auto q = scipy_orthogonal_quaternion(r);
  if (q[0] < 0 || (q[0] == 0 && (q[1] < 0 || (q[1] == 0 && (q[2] < 0 || (q[2] == 0 && q[3] < 0))))))
    q = -q;
  double a = 2 * std::atan2(norm(q.tail<3>()), q[0]);
  double s = a <= 1e-3 ? 2 + a * a / 12 + 7 * a * a * a * a / 2880 : a / std::sin(a / 2);
  return s * q.tail<3>();
}
} // namespace
HeadHumanFrames head_human_frames(const htmr::emr::HumanMotion &body, const StandardHead &standard,
                                  bool fitted) {
  body.validate();
  HeadHumanFrames out;
  const size_t T = body.num_frames(), J = body.joint_names.size();
  const int hi = body.index("head"), le = body.index("left_eye_smplhf"),
            re = body.index("right_eye_smplhf");
  const std::array<std::string, 12> names = {
      "pelvis",   "spine3",    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
      "left_hip", "right_hip", "left_knee",     "right_knee",     "left_ankle", "right_ankle"};
  std::array<int, 12> indices;
  for (size_t i = 0; i < names.size(); ++i)
    indices[i] = body.index(names[i]);
  for (size_t t = 0; t < T; ++t) {
    out.head.push_back(body.positions[t * J + hi]);
    out.eyes.push_back(.5 * (body.positions[t * J + le] + body.positions[t * J + re]));
    out.head_rotation.push_back(body.rotations[t * J + hi]);
    Points p;
    for (int i : indices)
      p.push_back(body.positions[t * J + i]);
    if (fitted) {
      auto fp = human_head_points(standard, head_names, out.head.back(), out.head_rotation.back(),
                                  body.rest_positions[hi], body.rest_positions[le],
                                  body.rest_positions[re]);
      p.insert(p.end(), fp.begin(), fp.end());
    }
    out.topology.push_back(std::move(p));
  }
  return out;
}
HeadRobotFrames head_robot_frames(const RobotKinematics &robot, const Eigen::MatrixXd &q,
                                  const std::string &torso) {
  need(q.cols() == robot.nq() && q.allFinite(), "head robot: invalid configuration shape/values");
  const std::array<std::string, 12> links = {
      robot.root_link(), "torso_link",       "left_shoulder_roll_link", "right_shoulder_roll_link",
      "left_elbow_link", "right_elbow_link", "left_hip_roll_link",      "right_hip_roll_link",
      "left_knee_link",  "right_knee_link",  "left_ankle_roll_link",    "right_ankle_roll_link"};
  HeadRobotFrames out;
  out.torso.reserve(q.rows());
  out.topology.reserve(q.rows());
  for (int t = 0; t < q.rows(); ++t) {
    auto fk = robot.forward(q.row(t).transpose());
    out.torso.push_back(fk.links.at(torso));
    Points points;
    points.reserve(links.size());
    for (const auto &link : links)
      points.push_back(pos(fk.links.at(link)));
    out.topology.push_back(std::move(points));
  }
  return out;
}
HeadHull head_convex_hull(std::span<const Vec3> p) {
  need(p.size() >= 4, "head: hull requires four vertices");
  Qh owner(p, false);
  qhT *qh = &owner.state;
  HeadHull h;
  std::vector<int> ids;
  vertexT *vertex;
  FORALLvertices ids.push_back(qh_pointid(qh, vertex->point));
  std::sort(ids.begin(), ids.end());
  for (int i : ids)
    h.points.push_back(p[i]);
  h.planes.resize(qh->num_facets, 4);
  facetT *facet;
  int k = 0;
  FORALLfacets {
    for (int i = 0; i < 3; ++i)
      h.planes(k, i) = facet->normal[i];
    h.planes(k++, 3) = facet->offset;
  }
  return h;
}
RobotHeadGeometry prepare_robot_head(const RawMesh &m, const Vec3 &center, const StandardHead &s,
                                     const Landmarks &labels, const HeadAvoidanceOptions &o) {
  RobotHeadGeometry h;
  h.center = center;
  h.fit = fit_head_points(m.vertices, s);
  for (const auto &[n, p] : labels)
    if (h.fit.contains(n))
      h.fit[n] = p;
  h.eye = .5 * (h.fit.at("left_eye") + h.fit.at("right_eye"));
  h.hull = head_convex_hull(m.vertices);
  if (o.head_slabs <= 1)
    h.pieces = {h.hull};
  else {
    double lo = inf, hi = -inf;
    for (const auto &p : m.vertices) {
      lo = std::min(lo, p[2]);
      hi = std::max(hi, p[2]);
    }
    double step = (hi - lo) / o.head_slabs;
    for (int i = 0; i < o.head_slabs; ++i) {
      auto cut =
          slice(slice(m, lo + i * step, 1), i + 1 == o.head_slabs ? hi : lo + (i + 1) * step, -1);
      if (cut.vertices.size() < 4)
        continue;
      Vec3 low = cut.vertices[0], high = low;
      for (const auto &p : cut.vertices) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
      }
      if ((high - low).minCoeff() < 1e-6)
        continue;
      h.pieces.push_back(head_convex_hull(cut.vertices));
    }
  }
  for (auto &p : h.pieces)
    if (o.head_robot_hull_points > 0 && p.points.size() > size_t(o.head_robot_hull_points))
      p = head_convex_hull(farthest(p.points, o.head_robot_hull_points));
  return h;
}
HeadAvoidance::HeadAvoidance(std::optional<RobotHeadGeometry> h, HeadAvoidanceOptions o)
    : head_(std::move(h)), options_(o) {
  for (double x :
       {o.head_near_m, o.head_far_m, o.head_sigma_frames, o.head_clearance_m, o.head_max_offset_m,
        o.head_max_push_m, o.head_fit_median_m, o.head_repush_resolve_mm, o.head_pin_sigma_frames,
        o.topo_decay_k, o.topo_reg, o.topo_sigma_frames, o.topo_max_m, o.topo_lift_low,
        o.topo_lift_high, o.head_turn, o.head_offset_sigma_frames, o.head_clear_sigma_frames})
    need(std::isfinite(x), "head: nonfinite options");
  need(o.head_sigma_frames > 0 && o.head_clear_sigma_frames > 0 && o.topo_sigma_frames > 0 &&
           o.head_clearance_m >= 0 && o.head_max_offset_m >= 0 && o.head_max_push_m >= 0 &&
           o.head_fit_median_m >= 0 && o.topo_reg >= 0 && o.topo_max_m >= 0,
       "head: invalid scale/smoothing options");
  need(o.head_far_m > o.head_near_m && o.topo_lift_high > o.topo_lift_low &&
           o.head_hull_points >= 4 && o.head_rounds >= 0,
       "head: invalid options");
}
Vector HeadAvoidance::phase_weights(const ObjectClip &c, const HeadHumanFrames &h) const {
  need(c.object_poses.size() == h.head.size(), "head: human frames");
  Vector w(h.head.size());
  for (int t = 0; t < w.size(); ++t) {
    need(c.object_poses[t].allFinite() && h.head[t].allFinite(),
         "head: nonfinite human/object pose");
    w[t] = distance_blend(norm(pos(c.object_poses[t]) - h.head[t]), options_.head_near_m,
                          options_.head_far_m);
  }
  return w;
}
Points HeadAvoidance::head_centers(const HeadRobotFrames &r) const {
  need(bool(head_), "head: absent robot geometry");
  Points h;
  for (const auto &p : r.torso) {
    need(p.allFinite(), "head: nonfinite torso pose");
    h.push_back(mv(rot(p), head_->center) + pos(p));
  }
  return h;
}
Vector HeadAvoidance::head_push(const ObjectClip &c, const HeadObjectGeometry &g,
                                const HeadRobotFrames &r, std::span<const Vec3> d,
                                std::span<const unsigned char> f) const {
  if (!head_)
    return Vector::Zero(d.size());
  auto h = head_centers(r);
  return push_along(tables(*head_, options_, c, g, r, d, f), radial(c, d, h), d.size(),
                    options_.head_clearance_m);
}
Points HeadAvoidance::head_clear(const ObjectClip &c, const HeadObjectGeometry &g,
                                 const HeadRobotFrames &r, std::span<const Vec3> d,
                                 std::span<const unsigned char> f) const {
  const size_t T = d.size();
  need(c.object_poses.size() == T && r.torso.size() == T && f.size() == T,
       "head clear: frame shapes");
  Points shift(T, Vec3::Zero());
  if (!head_ || std::none_of(f.begin(), f.end(), [](auto x) { return x; }))
    return shift;
  auto h = head_centers(r);
  std::vector<Points> dirs{radial(c, d, h)};
  for (int k : {1, -1, 0, 2}) {
    Points v;
    for (const auto &p : r.torso)
      v.push_back((k == -1 ? -1. : 1.) * rot(p).col(std::abs(k)));
    dirs.push_back(v);
  }
  for (int a : {0, 2})
    for (double b : {1., -1.}) {
      Points v;
      for (const auto &p : r.torso) {
        Vec3 x = rot(p).col(a) + b * rot(p).col(1);
        v.push_back(x / norm(x));
      }
      dirs.push_back(v);
    }
  auto tab = tables(*head_, options_, c, g, r, d, f);
  Vector best = Vector::Constant(T, inf);
  std::vector<unsigned char> active(f.begin(), f.end());
  for (size_t i = 0; i < dirs.size(); ++i) {
    Points u(T);
    for (size_t t = 0; t < T; ++t)
      u[t] = head_unit((h[t] + dirs[i][t]) - h[t]);
    auto p = push_along(tab, u, T, options_.head_clearance_m, active);
    for (size_t t = 0; t < T; ++t)
      if (p[t] < best[t] - 1e-6) {
        best[t] = p[t];
        shift[t] = p[t] * dirs[i][t];
      }
    if (i == 0) {
      for (size_t t = 0; t < T; ++t)
        active[t] = active[t] && p[t] > 0;
      if (std::none_of(active.begin(), active.end(), [](auto x) { return x; }))
        break;
    }
  }
  for (size_t t = 0; t < T; ++t)
    if (!std::isfinite(best[t]))
      shift[t].setZero();
  bool any = false;
  for (auto v : shift)
    any |= v.any();
  if (!any)
    return shift;
  shift = smooth(shift, options_.head_clear_sigma_frames);
  auto total = add(d, shift);
  Points u(T);
  for (size_t t = 0; t < T; ++t)
    u[t] = head_unit((pos(c.object_poses[t]) + d[t] + shift[t]) - h[t]);
  auto res =
      push_along(tables(*head_, options_, c, g, r, total, f), u, T, options_.head_clearance_m);
  if (res.any()) {
    res = envelope(res);
    for (size_t t = 0; t < T; ++t)
      shift[t] += res[t] * u[t];
  }
  return shift;
}
HeadRepushDecision HeadAvoidance::head_repush(const ObjectClip &c, const HeadObjectGeometry &g,
                                              const HeadRobotFrames &r, std::span<const Vec3> d,
                                              std::span<const unsigned char> f) const {
  if (!head_) {
    HeadRepushDecision out;
    out.extra.assign(d.size(), Vec3::Zero());
    return out;
  }
  auto v = head_push(c, g, r, d, f);
  if (v.any())
    v = envelope(v);
  auto u = radial(c, d, head_centers(r));
  HeadRepushDecision out;
  double max_m = 0;
  for (size_t t = 0; t < d.size(); ++t) {
    out.extra.push_back(v[t] * u[t]);
    max_m = std::max(max_m, norm(out.extra.back()));
  }
  out.max_mm = 1000 * max_m;
  out.apply = max_m >= 1e-3;
  out.resolve = out.apply && out.max_mm >= options_.head_repush_resolve_mm;
  return out;
}
HeadPin HeadAvoidance::head_pin(const HeadRobotFrames &r, const Vector &w) const {
  need(size_t(w.size()) == r.torso.size() && w.allFinite(), "head pin: phase shape/values");
  HeadPin p;
  p.torso = smooth_object_poses(r.torso, options_.head_pin_sigma_frames);
  p.centers = head_centers({p.torso, {}});
  p.weights = w;
  return p;
}
HeadTurnResult HeadAvoidance::head_turn(const HeadHumanFrames &h, const HeadRobotFrames &r,
                                        const Mat3 &off, const Vector &w) const {
  need(h.head.size() == r.torso.size() && h.head_rotation.size() == h.head.size() &&
           size_t(w.size()) == h.head.size(),
       "head turn: frame shapes");
  need(w.allFinite(), "head turn: nonfinite weights");
  Points rv;
  for (size_t t = 0; t < h.head.size(); ++t) {
    need(h.head[t].allFinite() && h.head_rotation[t].allFinite() && r.torso[t].allFinite() &&
             off.allFinite(),
         "head turn: nonfinite frames");
    Mat3 req = gemm(rot(r.torso[t]), off.transpose()), rd;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j)
        rd(i, j) = (req(i, 0) * h.head_rotation[t](j, 0) + req(i, 2) * h.head_rotation[t](j, 2)) +
                   req(i, 1) * h.head_rotation[t](j, 1);
    rv.push_back(rotvec(rd) * (options_.head_turn * w[t]));
  }
  rv = smooth(rv, options_.head_sigma_frames);
  HeadTurnResult out;
  std::vector<double> angles;
  for (size_t t = 0; t < rv.size(); ++t) {
    auto R = rotation_vector_matrix(rv[t]);
    Pose E = Pose::Identity();
    E.block<3, 3>(0, 0) = R;
    E.block<3, 1>(0, 3) = h.head[t] - mv(R, h.head[t]);
    out.transforms.push_back(E);
    out.rotations.push_back(R);
    double a = norm(rv[t]) * (180. / std::acos(-1.));
    out.max_degrees = std::max(out.max_degrees, a);
    if (w[t] > .5)
      angles.push_back(a);
  }
  out.median_degrees = median(angles);
  return out;
}
HeadOffsetResult HeadAvoidance::head_offset(const ObjectClip &c, const HeadObjectGeometry &g,
                                            const SceneMap &scene, const HeadHumanFrames &h,
                                            const HeadRobotFrames &r, const Mat3 &off,
                                            std::span<const Vec3> d, bool capped,
                                            std::span<const Mat3> turned) const {
  HeadOffsetResult out;
  if (!head_)
    return out;
  need(std::isfinite(scene.scale), "head offset: nonfinite scale");
  auto w = phase_weights(c, h);
  if (w.size() == 0 || w.maxCoeff() <= 0)
    return out;
  size_t T = d.size();
  need(T == h.head.size() && r.torso.size() == T, "head offset: frame shapes");
  if (options_.anchor_eyes)
    need(h.eyes.size() == T && h.head_rotation.size() == T,
         "head offset: missing actual eyes/rotation");
  need(turned.empty() || turned.size() == T, "head offset: turn frames");
  auto hr = head_centers(r);
  Points dh(T);
  std::vector<unsigned char> active(T);
  for (size_t t = 0; t < T; ++t) {
    auto ho = pos(c.object_poses[t]);
    Vec3 target;
    if (options_.anchor_eyes) {
      Vec3 eh = h.eyes[t];
      auto Rt = rot(r.torso[t]);
      Vec3 er = mv(Rt, head_->eye) + pos(r.torso[t]);
      if (!turned.empty())
        eh = mv(turned[t], eh - h.head[t]) + h.head[t];
      Vec3 oh = scene.scale * (ho - eh);
      if (turned.empty()) {
        Mat3 rd;
        for (int i = 0; i < 3; ++i)
          for (int l = 0; l < 3; ++l) {
            double v = 0;
            for (int k = 0; k < 3; ++k)
              for (int j = 0; j < 3; ++j)
                v += Rt(i, j) * off(k, j) * h.head_rotation[t](l, k);
            rd(i, l) = v;
          }
        oh = mv(rd, oh);
      }
      target = er + oh;
    } else
      target = hr[t] + scene.scale * (ho - h.head[t]);
    dh[t] = w[t] * (target - (ho + d[t]));
    double cap = capped ? options_.head_max_offset_m : inf;
    dh[t] *= std::min(1., cap / std::max(norm(dh[t]), 1e-12));
    active[t] = w[t] > 0;
    out.phase_frames += w[t] > .5;
  }
  dh = smooth(dh, options_.head_sigma_frames);
  auto shift = head_clear(c, g, r, add(d, dh), active);
  std::vector<double> ns, sel;
  double maxpush = 0;
  for (size_t t = 0; t < T; ++t) {
    double n = norm(shift[t]);
    ns.push_back(n);
    maxpush = std::max(maxpush, n);
    if (w[t] > .5)
      sel.push_back(n);
  }
  if (maxpush > options_.head_max_push_m ||
      median(sel.empty() ? ns : sel) > options_.head_fit_median_m) {
    out.skipped = true;
    auto clear = head_clear(c, g, r, d, active);
    bool any = false;
    double max = 0;
    for (auto v : clear) {
      any |= v.any();
      max = std::max(max, norm(v));
    }
    if (any)
      out.offset = clear;
    out.diagnostics["head_clear_mm_max"] = 1000 * max;
    return out;
  }
  dh = add(dh, shift);
  if (options_.head_offset_sigma_frames > 0) {
    dh = smooth(dh, options_.head_offset_sigma_frames);
    auto total = add(d, dh);
    Points u(T);
    for (size_t t = 0; t < T; ++t)
      u[t] = head_unit((pos(c.object_poses[t]) + d[t] + dh[t]) - hr[t]);
    auto res = push_along(tables(*head_, options_, c, g, r, total, active), u, T,
                          options_.head_clearance_m);
    if (res.any()) {
      res = envelope(res);
      for (size_t t = 0; t < T; ++t)
        dh[t] += res[t] * u[t];
    }
  }
  out.offset = dh;
  out.diagnostics["head_push_mm_max"] = 1000 * maxpush;
  double max = 0;
  std::vector<double> human, before, after;
  for (size_t t = 0; t < T; ++t) {
    max = std::max(max, norm(dh[t]));
    if (w[t] > .5) {
      human.push_back(1000 * scene.scale * norm(pos(c.object_poses[t]) - h.head[t]));
      before.push_back(1000 * norm(pos(c.object_poses[t]) + d[t] - hr[t]));
      after.push_back(1000 * norm(pos(c.object_poses[t]) + d[t] + dh[t] - hr[t]));
    }
  }
  out.diagnostics["head_offset_mm_max"] = 1000 * max;
  if (!human.empty()) {
    out.diagnostics["head_dist_mm_human_scaled_median"] = median(human);
    out.diagnostics["head_dist_mm_before_median"] = median(before);
    out.diagnostics["head_dist_mm_after_median"] = median(after);
  }
  return out;
}
Vector HeadAvoidance::lift_weight(const ObjectClip &c) const {
  auto low = lowest_vertices(c);
  Vector gap(low.size());
  if (c.table) {
    auto heights = support_heights(c, SceneMap{}, low);
    for (size_t t = 0; t < low.size(); ++t)
      gap[t] = low[t][2] - heights[t];
  } else {
    double min = inf;
    for (auto p : low)
      min = std::min(min, p[2]);
    for (size_t t = 0; t < low.size(); ++t)
      gap[t] = low[t][2] - min;
  }
  for (auto &x : gap)
    x = std::clamp(
        (x - options_.topo_lift_low) / (options_.topo_lift_high - options_.topo_lift_low), 0., 1.);
  return gap;
}
Matrix head_laplacian_topology(std::span<const Vec3> p, double decay, double eps) {
  Qh owner(p, true);
  qhT *qh = &owner.state;
  std::vector<std::vector<int>> adj(p.size());
  facetT *facet;
  vertexT *vertex, **vertexp;
  FORALLfacets {
    if (facet->upperdelaunay)
      continue;
    std::vector<int> ids;
    FOREACHvertex_(facet->vertices) {
      int i = qh_pointid(qh, vertex->point);
      if (i >= 0 && size_t(i) < p.size())
        ids.push_back(i);
    }
    for (int a : ids)
      for (int b : ids)
        if (a != b && std::find(adj[a].begin(), adj[a].end(), b) == adj[a].end())
          adj[a].push_back(b);
  }
  Matrix L = Matrix::Zero(p.size(), p.size());
  for (size_t i = 0; i < p.size(); ++i) {
    std::vector<double> w;
    for (int j : adj[i])
      w.push_back(-decay * norm(p[j] - p[i]));
    numpy_exp_inplace(w);
    double row = 0;
    for (double x : w)
      row += x;
    for (size_t k = 0; k < w.size(); ++k)
      L(i, adj[i][k]) = -w[k] / (row > eps ? row : 1);
    if (!w.empty())
      L(i, i) = 1;
  }
  return L;
}
HeadOffsetResult HeadAvoidance::topology_offset(const ObjectClip &c, const SceneMap &s,
                                                const HeadHumanFrames &h, const HeadRobotFrames &r,
                                                std::span<const Vec3> d, const Vector &held) const {
  HeadOffsetResult out;
  size_t T = d.size();
  need(c.object_poses.size() == T && size_t(held.size()) == T && held.allFinite() &&
           h.topology.size() == T && r.topology.size() == T && r.torso.size() == T,
       "topology: frame shapes");
  Vector w = lift_weight(c);
  Vector hw = options_.head_relation && head_ ? phase_weights(c, h) : Vector::Zero(T);
  for (size_t t = 0; t < T; ++t)
    w[t] = (std::clamp(held[t], 0., 1.) * w[t]) * (1 - hw[t]);
  if (T == 0 || w.maxCoeff() <= 0)
    return out;
  std::vector<Points> local;
  int per = std::max(4, options_.topo_object_points / std::max(1, int(c.parts.size())));
  for (const auto &p : c.parts)
    local.push_back(farthest(hull_support(p.support_vertices).vertices, per));
  Points corners;
  if (c.table) {
    auto lo = mean(c.table->vertices), hi = lo;
    for (auto p : c.table->vertices) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    Eigen::Index thin;
    (hi - lo).minCoeff(&thin);
    std::vector<int> ax;
    for (int k = 0; k < 3; ++k)
      if (k != thin)
        ax.push_back(k);
    for (double a : {lo[ax[0]], hi[ax[0]]})
      for (double b : {lo[ax[1]], hi[ax[1]]}) {
        Vec3 p = Vec3::Zero();
        p[ax[0]] = a;
        p[ax[1]] = b;
        p[thin] = hi[thin];
        corners.push_back(p);
      }
  }
  Points offsets(T, Vec3::Zero());
  for (size_t t = 0; t < T; ++t)
    if (w[t] > 0) {
      Points ph = h.topology[t], pr = r.topology[t];
      if (options_.topo_head) {
        need(bool(head_), "topology: head fit unavailable");
        for (const auto &n : head_names)
          pr.push_back(mv(rot(r.torso[t]), head_->fit.at(n)) + pos(r.torso[t]));
      }
      need(ph.size() == pr.size(), "topology: human/robot body keypoint mismatch");
      for (auto p : corners) {
        p = mv(rot(c.table->poses[t]), p) + pos(c.table->poses[t]);
        ph.push_back(p);
        pr.push_back(s.point(p));
      }
      int nb = ph.size(), no = 0;
      for (size_t j = 0; j < local.size(); ++j)
        for (auto p : local[j]) {
          p = mv(rot(c.parts[j].poses[t]), p) + pos(c.parts[j].poses[t]);
          ph.push_back(p);
          pr.push_back(p + d[t]);
          ++no;
        }
      Matrix L = head_laplacian_topology(ph, options_.topo_decay_k);
      Vector a(L.rows());
      for (int i = 0; i < L.rows(); ++i) {
        std::vector<double> row(no);
        for (int j = 0; j < no; ++j)
          row[j] = L(i, nb + j);
        a[i] = sum(row.data(), row.size());
      }
      Matrix residual = s.scale * gemm(L, mat(ph)) - gemm(L, mat(pr));
      Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> rr = residual;
      Vec3 numerator;
      HTMR_HOI_GEMV(101, 112, rr.rows(), rr.cols(), 1, rr.data(), rr.cols(), a.data(), 1, 0,
                    numerator.data(), 1);
      double den = HTMR_HOI_DDOT(a.size(), a.data(), 1, a.data(), 1) + options_.topo_reg * no;
      offsets[t] = numerator / den;
    }
  for (size_t t = 0; t < T; ++t)
    offsets[t] *= w[t];
  offsets = smooth(offsets, options_.topo_sigma_frames);
  double max = 0;
  std::vector<double> ns;
  std::array<std::vector<double>, 3> xyz;
  for (size_t t = 0; t < T; ++t) {
    offsets[t] *= std::min(1., options_.topo_max_m / std::max(norm(offsets[t]), 1e-12));
    max = std::max(max, norm(offsets[t]));
    if (w[t] > .5) {
      ns.push_back(1000 * norm(offsets[t]));
      for (int j = 0; j < 3; ++j) xyz[j].push_back(1000 * offsets[t][j]);
      ++out.phase_frames;
    }
  }
  out.offset = offsets;
  out.diagnostics["topology_offset_mm_max"] = 1000 * max;
  out.diagnostics["topology_offset_mm_median_held"] = median(ns);
  if (!ns.empty()) out.median_xyz_held_mm = Vec3(median(xyz[0]), median(xyz[1]), median(xyz[2]));
  return out;
}
std::vector<Pose> head_transform_poses(std::span<const Pose> world, std::span<const Pose> local) {
  need(world.size() == local.size(), "head: world/local pose count");
  std::vector<Pose> out;
  out.reserve(world.size());
  for (size_t t = 0; t < world.size(); ++t) {
    need(world[t].allFinite() && local[t].allFinite(), "head: nonfinite pose");
    out.push_back(gemm(world[t], local[t]));
  }
  return out;
}
HeadTopologyResult HeadAvoidance::apply_topology_and_head_turn(
    const ObjectClip &c, const HeadObjectGeometry &g, const SceneMap &s, const HeadHumanFrames &h,
    const Mat3 &off, std::span<const Vec3> d, const Vector &held, bool articulated,
    const HeadTopologyCallbacks &cb) const {
  HeadTopologyResult out;
  out.clip = c;
  out.delta.assign(d.begin(), d.end());
  Vector hw;
  bool turn = false;
  if (options_.head_relation && head_ && options_.head_turn > 0) {
    hw = phase_weights(c, h);
    turn = hw.size() && hw.maxCoeff() > 0;
  }
  if (!options_.object_topology && !turn)
    return out;
  need(bool(cb.solve_body_only) && bool(cb.retarget_palms), "head topology: missing callback");
  out.body_only = cb.solve_body_only();
  if (turn && !articulated) {
    out.turn_attempted = true;
    auto tr = head_turn(h, *out.body_only, off, hw);
    need(c.parts.size() == 1, "head turn: rigid clip requires one part");
    auto turned = c;
    turned.object_poses = head_transform_poses(tr.transforms, c.object_poses);
    turned.parts[0].poses = head_transform_poses(tr.transforms, c.parts[0].poses);
    auto placed = place_object(turned, s);
    out.turn_fit = head_offset(turned, g, s, h, *out.body_only, off, placed, false, tr.rotations);
    if (out.turn_fit.offset && !out.turn_fit.skipped) {
      out.clip = std::move(turned);
      out.delta = std::move(placed);
      out.accepted_turn = std::move(tr);
      cb.retarget_palms(out.delta, out.accepted_turn->transforms);
    }
  }
  if (options_.object_topology) {
    out.topology = topology_offset(out.clip, s, h, *out.body_only, out.delta, held);
    if (out.topology.offset) {
      out.delta = add(out.delta, *out.topology.offset);
      auto lift = support_lift(out.clip, s, out.delta);
      for (size_t t = 0; t < out.delta.size(); ++t)
        out.delta[t][2] += lift[t];
      cb.retarget_palms(out.delta, {});
    }
  }
  return out;
}
HeadRelationResult HeadAvoidance::apply_head_relation(
    const ObjectClip &c, const HeadObjectGeometry &g, const SceneMap &s, const HeadHumanFrames &h,
    const HeadRobotFrames &r, const Mat3 &off, std::span<const Vec3> d, const Vector &hw,
    const HeadRelationCallbacks &cb, std::span<const Mat3> turned) const {
  need(bool(cb.solve) && bool(cb.update_targets) && size_t(hw.size()) == d.size(),
       "head relation: callbacks/phase shape");
  HeadRelationResult out;
  out.delta.assign(d.begin(), d.end());
  out.robot = r;
  out.initial = head_offset(c, g, s, h, r, off, d, true, turned);
  std::optional<HeadPin> pin;
  if (out.initial.offset) {
    out.delta = add(out.delta, *out.initial.offset);
    pin = head_pin(r, hw);
    cb.update_targets(out.delta, pin);
  }
  out.robot = cb.solve(out.delta, bool(out.initial.offset));
  if (out.initial.offset) {
    std::vector<unsigned char> mask(hw.size());
    for (int i = 0; i < hw.size(); ++i)
      mask[i] = hw[i] > 0;
    for (int k = 0; k < options_.head_rounds; ++k) {
      auto extra = head_repush(c, g, out.robot, out.delta, mask);
      out.repushes.push_back(extra);
      if (!extra.apply)
        break;
      out.delta = add(out.delta, extra.extra);
      cb.update_targets(out.delta, pin);
      if (!extra.resolve)
        break;
      out.robot = cb.solve(out.delta, true);
    }
  }
  return out;
}
HeadAvoidanceOptions head_avoidance_options(const umr::Value &v) {
  HeadAvoidanceOptions o;
  auto number = [&](const char *n) {
    auto *p = v.find(n);
    need(p, "head: missing configuration key");
    if (p->kind == umr::Value::Kind::Float) {
      need(std::isfinite(p->real), "head: nonfinite config number");
      return p->real;
    }
    if (p->kind == umr::Value::Kind::Integer)
      return std::stod(p->text);
    throw std::invalid_argument(std::string("head: invalid number ") + n);
  };
  auto flag = [&](const char *n) {
    auto *p = v.find(n);
    need(p && p->kind == umr::Value::Kind::Bool, "head: invalid boolean");
    return p->boolean;
  };
  auto integer = [&](const char *n) {
    double x = number(n);
    need(std::isfinite(x) && x >= 0 && x <= std::numeric_limits<int>::max() && std::floor(x) == x,
         "head: invalid integer config");
    return int(x);
  };
#define NUM(x) o.x = number(#x)
#define INT(x) o.x = integer(#x)
#define FLAG(x) o.x = flag(#x)
  FLAG(head_relation);
  FLAG(object_topology);
  FLAG(topo_head);
  NUM(head_near_m);
  NUM(head_far_m);
  NUM(head_sigma_frames);
  NUM(head_clearance_m);
  NUM(head_max_offset_m);
  NUM(head_max_push_m);
  NUM(head_fit_median_m);
  INT(head_rounds);
  NUM(head_repush_resolve_mm);
  NUM(head_pin_sigma_frames);
  INT(head_hull_points);
  INT(head_slabs);
  INT(topo_object_points);
  NUM(topo_decay_k);
  NUM(topo_reg);
  NUM(topo_sigma_frames);
  NUM(topo_max_m);
  NUM(head_turn);
  NUM(head_offset_sigma_frames);
  NUM(head_clear_sigma_frames);
  auto *p = v.find("head_robot_hull_points");
  need(p, "head: missing hull setting");
  o.head_robot_hull_points =
      p->kind == umr::Value::Kind::Null ? 0 : integer("head_robot_hull_points");
  p = v.find("topo_lift_m");
  need(p && p->items.size() == 2, "head: invalid lift interval");
  auto n = [](const umr::Value &x) {
    return x.kind == umr::Value::Kind::Float ? x.real : std::stod(x.text);
  };
  o.topo_lift_low = n(p->items[0]);
  o.topo_lift_high = n(p->items[1]);
  p = v.find("head_anchor");
  need(p && p->kind == umr::Value::Kind::String, "head: missing anchor");
  o.anchor_eyes = p->text == "eyes";
  return o;
#undef INT
#undef NUM
#undef FLAG
}
} // namespace htmr::emr::hoi

namespace htmr::emr::hoi {
std::optional<RobotHeadGeometry>
robot_head_from_mujoco(const mjModel_ &m, const std::string &torso, const std::string &mesh,
                       std::span<const int> geoms, const StandardHead &s, const Landmarks &labels,
                       const HeadAvoidanceOptions &o) {
  int g = -1;
  for (int i : geoms) {
    need(i >= 0 && i < m.ngeom, "head: geom index");
    int mid = m.geom_dataid[i];
    if (mid >= 0 && m.geom_type[i] == mjGEOM_MESH) {
      const char *n = mj_id2name(&m, mjOBJ_MESH, mid);
      if (n && mesh == n) {
        g = i;
        break;
      }
    }
  }
  if (g < 0)
    return {};
  int tb = mj_name2id(&m, mjOBJ_BODY, torso.c_str());
  need(tb >= 0, "head: torso missing from evaluation model");
  int mid = m.geom_dataid[g], body = m.geom_bodyid[g];
  Eigen::Vector4d q;
  for (int i = 0; i < 4; ++i)
    q[i] = m.geom_quat[4 * g + i];
  q /= std::sqrt(((q[0] * q[0] + q[1] * q[1]) + q[2] * q[2]) + q[3] * q[3]);
  double w = q[0], x = q[1], y = q[2], z = q[3];
  Mat3 R;
  R << x * x - y * y - z * z + w * w, 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w),
      -x * x + y * y - z * z + w * w, 2 * (y * z - x * w), 2 * (x * z - y * w), 2 * (y * z + x * w),
      -x * x - y * y + z * z + w * w;
  Vec3 p(m.geom_pos + 3 * g);
  std::vector<std::string> fixed;
  if (body != tb) {
    int b = body;
    while (b != tb) {
      need(b != 0, "head: mesh not descended from torso");
      for (int j = m.body_jntadr[b]; j < m.body_jntadr[b] + m.body_jntnum[b]; ++j) {
        const char *n = mj_id2name(&m, mjOBJ_JOINT, j);
        need(n, "head: unnamed fixed head joint");
        fixed.push_back(n);
      }
      b = m.body_parentid[b];
    }
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(&m), mj_deleteData);
    need(bool(d), "head: allocation failed");
    std::copy(m.qpos0, m.qpos0 + m.nq, d->qpos);
    mj_kinematics(&m, d.get());
    Mat3 Rt, Rg;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        Rt(i, j) = d->xmat[9 * tb + 3 * i + j];
        Rg(i, j) = d->geom_xmat[9 * g + 3 * i + j];
      }
    R = gemm(Rt.transpose(), Rg);
    Matrix v(3, 1);
    v.col(0) = Vec3(d->geom_xpos + 3 * g) - Vec3(d->xpos + 3 * tb);
    p = gemm(Rt.transpose(), v).col(0);
  }
  Matrix v(m.mesh_vertnum[mid], 3);
  for (int i = 0; i < v.rows(); ++i)
    for (int k = 0; k < 3; ++k)
      v(i, k) = m.mesh_vert[3 * (m.mesh_vertadr[mid] + i) + k];
  Matrix transformed = gemm(v, R.transpose());
  RawMesh raw;
  for (int i = 0; i < v.rows(); ++i)
    raw.vertices.push_back(transformed.row(i).transpose() + p);
  for (int i = 0; i < m.mesh_facenum[mid]; ++i) {
    auto f = m.mesh_face + 3 * (m.mesh_faceadr[mid] + i);
    raw.faces.push_back({f[0], f[1], f[2]});
  }
  auto out = prepare_robot_head(raw, p, s, labels, o);
  out.link = torso;
  out.mesh = mesh;
  std::reverse(fixed.begin(), fixed.end());
  out.fixed_joints = std::move(fixed);
  return out;
}
} // namespace htmr::emr::hoi
