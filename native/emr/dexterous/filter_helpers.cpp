#include "filter_helpers.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include "filter_torch_profile.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
namespace htmr::emr::dexterous {
namespace {
using V = Eigen::Vector3d;
using Q = Eigen::Vector4d;
using M = Eigen::Matrix3d;
double dot(const V &a, const V &b) {
  return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
}
double norm(const V &a) { return std::sqrt(dot(a, a)); }
double qnorm(const Q &q) {
  return std::sqrt(((q[0] * q[0] + q[1] * q[1]) + q[2] * q[2]) + q[3] * q[3]);
}
Q normalized(Q q) {
  double n = qnorm(q);
  for (int i = 0; i < 4; ++i)
    q[i] /= n;
  return q;
}
M rot(const MovingFrame &f, int t) {
  M r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      r(i, j) = f.rotation(t, 3 * i + j);
  return r;
}
void put(MovingFrame &f, int t, const M &r) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      f.rotation(t, 3 * i + j) = r(i, j);
}
Q quat(const M &r) {
  auto q = htmr::emr::scipy_orthogonal_quaternion(r);
  return {q[1], q[2], q[3], q[0]};
}
M mat(const Q &q) {
  double x = q[0], y = q[1], z = q[2], w = q[3];
  M r;
  r << x * x - y * y - z * z + w * w, 2 * (x * y - z * w), 2 * (x * z + y * w),
      2 * (x * y + z * w), -x * x + y * y - z * z + w * w, 2 * (y * z - x * w),
      2 * (x * z - y * w), 2 * (y * z + x * w), -x * x - y * y + z * z + w * w;
  return r;
}
// Installed SciPy oracle composes the vector part via a separately rounded
// cross product (not the algebraically expanded current upstream expression).
Q multiply(const Q &p, const Q &q) {
  Q r;
  r << p[3] * q[0] + q[3] * p[0] + (p[1] * q[2] - p[2] * q[1]),
      p[3] * q[1] + q[3] * p[1] + (p[2] * q[0] - p[0] * q[2]),
      p[3] * q[2] + q[3] * p[2] + (p[0] * q[1] - p[1] * q[0]),
      ((p[3] * q[3] - p[0] * q[0]) - p[1] * q[1]) - p[2] * q[2];
  return normalized(r);
}
Q inverse(Q q) {
  q.head<3>() = -q.head<3>();
  return q;
}
Q from_vec(const V &v) {
  double a = norm(v), a2 = a * a;
  double s = a <= 1e-3 ? .5 - a2 / 48. + a2 * a2 / 3840. : std::sin(a / 2) / a;
  return {s * v[0], s * v[1], s * v[2], std::cos(a / 2)};
}
V to_vec(Q q) {
  if (q[3] < 0 ||
      (q[3] == 0 &&
       (q[0] < 0 || (q[0] == 0 && (q[1] < 0 || (q[1] == 0 && q[2] < 0))))))
    q = -q;
  double a = 2 * std::atan2(norm(q.head<3>()), q[3]), a2 = a * a;
  double s = a <= 1e-3 ? 2 + a2 / 12 + 7 * a2 * a2 / 2880 : a / std::sin(a / 2);
  return s * q.head<3>();
}
Q blendq(const Q &a, const Q &b, double w) {
  return multiply(b, from_vec(to_vec(multiply(inverse(b), a)) * w));
}
V mv(const M &a, const V &v, bool pair02 = false) {
  V r;
  for (int i = 0; i < 3; ++i)
    r[i] = pair02 ? (a(i, 0) * v[0] + a(i, 2) * v[2]) + a(i, 1) * v[1]
                  : (a(i, 0) * v[0] + a(i, 1) * v[1]) + a(i, 2) * v[2];
  return r;
}
M mm(const M &a, const M &b) {
  M r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      r(i, j) = (a(i, 0) * b(0, j) + a(i, 1) * b(1, j)) + a(i, 2) * b(2, j);
  return r;
}
void check(const MovingFrame &f, int n) {
  if (f.rotation.rows() != n || f.translation.rows() != n)
    throw std::invalid_argument("pose frame count");
}
ContactMask dilate(const ContactMask &h, int w) {
  ContactMask r(h.size());
  for (int t = 0; t < int(h.size()); ++t)
    for (int k = 0; k < w; ++k) {
      int j = t + k - (w - 1) / 2;
      if (j >= 0 && j < int(h.size()) && h[j])
        r[t] = true;
    }
  return r;
}
// ndimage uniform_filter1d uses a running sum: add incoming minus outgoing.
Eigen::VectorXd mean_filter(const Eigen::VectorXd &x, int w) {
  int n = x.size();
  Eigen::VectorXd r(n);
  if (!n)
    return r;
  auto get = [&](int i) { return x[std::clamp(i, 0, n - 1)]; };
  double sum = 0;
  for (int k = -w / 2; k < w - w / 2; ++k)
    sum += get(k);
  r[0] = sum / w;
  for (int i = 1; i < n; ++i) {
    sum += get(i + w - w / 2 - 1) - get(i - w / 2 - 1);
    r[i] = sum / w;
  }
  return r;
}
Eigen::MatrixXd rows(const MovingFrame &f) {
  int n = f.rotation.rows();
  Eigen::MatrixXd x(n, 7);
  x.leftCols(3) = f.translation;
  Q prev;
  for (int i = 0; i < n; ++i) {
    Q q = quat(rot(f, i));
    if (i && q.dot(prev) < 0)
      q = -q;
    x.block<1, 4>(i, 3) = q.transpose();
    prev = q;
  }
  return x;
}
Eigen::MatrixXd fill(const Eigen::MatrixXd &a, const ContactMask &keep) {
  std::vector<int> ids;
  for (int i = 0; i < int(keep.size()); ++i)
    if (keep[i])
      ids.push_back(i);
  if (ids.empty())
    throw std::invalid_argument("no interpolation samples");
  Eigen::MatrixXd r = a;
  for (int i = 0; i < a.rows(); ++i)
    if (!keep[i]) {
      auto it = std::lower_bound(ids.begin(), ids.end(), i);
      int hi = it == ids.end() ? ids.back() : *it;
      int lo = it == ids.begin() ? ids.front() : *(it - 1);
      for (int j = 0; j < a.cols(); ++j)
        r(i, j) = lo == hi
                      ? a(lo, j)
                      : (a(hi, j) - a(lo, j)) / (hi - lo) * (i - lo) + a(lo, j);
    }
  return r;
}
double median(std::vector<double> a) {
  std::sort(a.begin(), a.end());
  auto n = a.size();
  return n % 2 ? a[n / 2] : (a[n / 2 - 1] + a[n / 2]) / 2.;
}
} // namespace
MovingFrame blend_pose(const MovingFrame &a, const MovingFrame &b,
                       const Eigen::VectorXd &w) {
  int n = a.rotation.rows();
  check(a, n);
  check(b, n);
  if (w.size() != n)
    throw std::invalid_argument("weight count");
  MovingFrame out = a;
  for (int t = 0; t < n; ++t) {
    put(out, t, mat(blendq(quat(rot(a, t)), quat(rot(b, t)), w[t])));
    for (int j = 0; j < 3; ++j)
      out.translation(t, j) =
          w[t] * a.translation(t, j) + (1 - w[t]) * b.translation(t, j);
  }
  return out;
}
Eigen::MatrixXd contact_blend(const Eigen::MatrixXd &a,
                              const Eigen::MatrixXd &b, const ContactMask &held,
                              int window) {
  if (a.rows() != b.rows() || a.cols() != b.cols() || a.cols() < 6 ||
      held.size() != size_t(a.rows()))
    throw std::invalid_argument("contact blend dimensions");
  int n = a.rows(), win = std::max(1, window);
  auto h = dilate(held, win);
  Eigen::VectorXd w(n);
  for (int t = 0; t < n; ++t)
    w[t] = h[t];
  w = mean_filter(w, win);
  Eigen::MatrixXd out = a;
  for (int t = 0; t < n; ++t) {
    for (int j = 0; j < 3; ++j)
      out(t, j) = w[t] * a(t, j) + (1 - w[t]) * b(t, j);
    out.block<1, 3>(t, 3) = to_vec(blendq(from_vec(a.block<1, 3>(t, 3)),
                                          from_vec(b.block<1, 3>(t, 3)), w[t]))
                                .transpose();
  }
  // Match the original scalar Torch sum and avoid an extra SG pass.
  for (int t = 1; t < n; ++t) {
    V v = out.block<1, 3>(t, 3), prev = out.block<1, 3>(t - 1, 3);
    double s = dot(v, v);
    if (s < 1e-6)
      continue;
    // Original Torch scalar tensor sqrt dispatches to MKL VML, not libm.
    double a = detail::torch_scalar_sqrt(s);
    V u;
    for (int j = 0; j < 3; ++j)
      u[j] = v[j] / a;
    double turns = std::nearbyint((dot(u, prev) - a) / (2 * std::numbers::pi));
    out.block<1, 3>(t, 3) =
        (u * (a + 2 * std::numbers::pi * turns)).transpose();
  }
  return out;
}
SmoothedPose smooth_pose(const MovingFrame &f, int window, int order,
                         const MovingFrame *ref, const ContactMask *held,
                         double spike_k, double floor_deg, double floor_mm,
                         int iterations) {
  int n = f.rotation.rows();
  check(f, n);
  int win = std::min(window, n % 2 ? n : n - 1);
  if (win <= order + 1)
    return {f, 0};
  auto x = rows(f);
  Eigen::MatrixXd xr;
  ContactMask near;
  if (ref && held &&
      std::any_of(held->begin(), held->end(), [](bool x) { return x; })) {
    check(*ref, n);
    if (held->size() != size_t(n))
      throw std::invalid_argument("held count");
    MovingFrame rel = f;
    for (int t = 0; t < n; ++t) {
      M rh = rot(*ref, t).transpose();
      put(rel, t, mm(rh, rot(f, t)));
      rel.translation.row(t) = mv(rh, f.translation.row(t).transpose() -
                                          ref->translation.row(t).transpose())
                                   .transpose();
    }
    xr = rows(rel);
    near = dilate(*held, win);
  }
  ContactMask good(n, true), all(n, true);
  auto jumps = [&](const Eigen::MatrixXd &a, const ContactMask &sel) {
    auto fit = savgol_filter(fill(a, good), win, order);
    std::vector<double> deg(n), dist(n), ds, ms;
    bool any = false;
    for (int i = 0; i < n; ++i)
      any |= good[i] && sel[i];
    for (int i = 0; i < n; ++i) {
      Q q = fit.block<1, 4>(i, 3).transpose();
      q = normalized(q);
      double d = 0;
      for (int k = 0; k < 4; ++k)
        d += q[k] * a(i, 3 + k);
      deg[i] = (2 * std::acos(std::clamp(std::abs(d), 0., 1.))) *
               (180. / std::numbers::pi);
      dist[i] = 1000 * norm(a.block<1, 3>(i, 0).transpose() -
                            fit.block<1, 3>(i, 0).transpose());
      if (good[i] && (!any || sel[i])) {
        ds.push_back(deg[i]);
        ms.push_back(dist[i]);
      }
    }
    double td = std::max(floor_deg, spike_k * 1.4826 * median(ds)),
           tm = std::max(floor_mm, spike_k * 1.4826 * median(ms));
    ContactMask bad(n);
    for (int i = 0; i < n; ++i)
      bad[i] = deg[i] > td || dist[i] > tm;
    return bad;
  };
  for (int it = 0; it < iterations; ++it) {
    auto bad = jumps(x, all);
    if (xr.size()) {
      auto rel = jumps(xr, near);
      for (int i = 0; i < n; ++i)
        bad[i] = bad[i] && (rel[i] || !near[i]);
    }
    int count = 0;
    for (int i = 0; i < n; ++i) {
      good[i] = !bad[i];
      count += good[i];
    }
    if (count < order + 2) {
      good.assign(n, true);
      break;
    }
  }
  auto xs = savgol_filter(fill(x, good), win, order);
  SmoothedPose out{f, 0};
  int bad = 0;
  for (int i = 0; i < n; ++i) {
    Q q = normalized(xs.block<1, 4>(i, 3).transpose());
    put(out.frame, i, mat(normalized(q)));
    out.frame.translation.row(i) = xs.block<1, 3>(i, 0);
    bad += !good[i];
  }
  out.replaced_fraction = double(bad) / n;
  return out;
}
Eigen::VectorXd follow_weight(const MovingFrame &raw, const MovingFrame &sm,
                              const Eigen::MatrixXd &k, const ContactMask &held,
                              std::array<double, 2> gate,
                              std::array<double, 2> ratio, int erode) {
  int n = raw.rotation.rows();
  check(raw, n);
  check(sm, n);
  if (k.rows() != n || k.cols() != 63 || held.size() != size_t(n) || erode < 1)
    throw std::invalid_argument("follow dimensions");
  if (n < 3 || !std::any_of(held.begin(), held.end(), [](bool x) { return x; }))
    return Eigen::VectorXd::Zero(n);
  std::vector<M> rr(n);
  std::vector<V> pr(n);
  std::vector<std::array<V, 3>> kh(n), lo(n);
  Eigen::VectorXd m(n), e = Eigen::VectorXd::Zero(n);
  int ids[3] = {0, 5, 17};
  for (int t = 0; t < n; ++t) {
    V pts[3];
    for (int j = 0; j < 3; ++j)
      pts[j] = k.block<1, 3>(t, ids[j] * 3).transpose();
    V x = .5 * (pts[1] + pts[2]) - pts[0];
    x /= norm(x);
    V z = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
    z -= dot(z, x) * x;
    z /= norm(z);
    M rh;
    rh.col(0) = x;
    rh.col(1) = z.cross(x);
    rh.col(2) = z;
    M r = rot(raw, t), rs = rot(sm, t);
    rr[t] = mm(rh.transpose(), r);
    pr[t] = mv(rh.transpose(), raw.translation.row(t).transpose() - pts[0]);
    double d = 0;
    for (int j = 0; j < 3; ++j) {
      V loc = mv(r.transpose(), pts[j] - raw.translation.row(t).transpose());
      d += norm(pts[j] -
                (mv(rs, loc, true) + sm.translation.row(t).transpose()));
      kh[t][j] = mv(rh.transpose(), pts[j] - pts[0]);
      lo[t][j] = mv(rr[t].transpose(), kh[t][j] - pr[t]);
    }
    m[t] = 1000 * (d / 3.);
  }
  for (int s : {1, 2})
    for (int t = 0; t < n; ++t) {
      int a = std::max(0, t - s), b = std::min(n - 1, t + s);
      double d = 0;
      for (int j = 0; j < 3; ++j) {
        V mid = .5 * ((mv(rr[a], lo[t][j], true) + pr[a]) +
                      mv(rr[b], lo[t][j], true) + pr[b]);
        d += norm(kh[t][j] - mid);
      }
      e[t] = std::max(e[t], 1000 * (d / 3.));
    }
  Eigen::VectorXd a(n), v(n);
  for (int t = 0; t < n; ++t)
    a[t] = std::clamp((ratio[1] - e[t] / (m[t] + .5)) / (ratio[1] - ratio[0]),
                      0., 1.);
  auto near = dilate(held, 5);
  auto reflect = [&](int i) {
    while (i < 0 || i >= n)
      i = i < 0 ? -i - 1 : 2 * n - i - 1;
    return i;
  };
  for (int t = 0; t < n; ++t) {
    double mn = 1;
    for (int j = 0; j < erode; ++j)
      mn = std::min(mn, a[reflect(t + j - erode / 2)]);
    double g = std::clamp((m[t] - gate[0]) / (gate[1] - gate[0]), 0., 1.);
    g = g * g * (3 - 2 * g);
    v[t] = mn * g * near[t];
  }
  v = mean_filter(v, 5);
  for (int t = 0; t < n; ++t)
    v[t] = std::clamp(v[t], 0., 1.);
  return v;
}
} // namespace htmr::emr::dexterous
