#include "contact_preparation.hpp"
#include "numpy_profile.hpp"
#include "umr/sparse_solve.hpp"
#include <algorithm>
#include <map>
#include <numeric>
namespace htmr::emr {
namespace {
using Vec = Eigen::VectorXd;
using Mat = Eigen::MatrixXd;
using V = Eigen::Vector3d;
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
// ContactAnchors construction runs again on every dataclasses.replace/with_forces.
void reconstruct(HandAnchors&a){for(auto&frame:a)for(auto&v:frame){need(v.point.allFinite()&&v.direction.allFinite()&&std::isfinite(v.force)&&v.force>=0,"invalid contact anchor");if(!v.active){v={};continue;}double n=v.direction.norm();need(n>=1e-9,"active contact needs a direction");v.direction/=std::max(n,1e-12);}}
double pairwise(const double *a, int n) {
  if (n < 8) {
    double s = -0.;
    for (int i = 0; i < n; ++i)
      s += a[i];
    return s;
  }
  if (n <= 128) {
    double r[8];
    std::copy_n(a, 8, r);
    int i = 8;
    for (; i < n - (n % 8); i += 8)
      for (int j = 0; j < 8; ++j)
        r[j] += a[i + j];
    double s =
        ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; ++i)
      s += a[i];
    return s;
  }
  int h = n / 2;
  h -= h % 8;
  return pairwise(a, h) + pairwise(a + h, n - h);
}
using Run = std::pair<int, int>;
std::vector<Run> runs(const std::vector<bool> &a) {
  std::vector<Run> out;
  for (int i = 0; i < int(a.size());) {
    if (!a[i]) {
      ++i;
      continue;
    }
    int s = i;
    while (i < int(a.size()) && a[i])
      ++i;
    out.emplace_back(s, i);
  }
  return out;
}
HandActivity blinks(HandActivity out, int on, int off) {
  for (int r = 0; r < out.cols(); ++r) {
    std::vector<bool> col(out.rows());
    for (int t = 0; t < out.rows(); ++t)
      col[t] = !out(t, r);
    for (auto [s, e] : runs(col))
      if (s > 0 && e < out.rows() && e - s < off)
        for (int t = s; t < e; ++t)
          out(t, r) = true;
    for (int t = 0; t < out.rows(); ++t)
      col[t] = out(t, r);
    for (auto [s, e] : runs(col))
      if (e - s < on)
        for (int t = s; t < e; ++t)
          out(t, r) = false;
  }
  return out;
}
std::vector<bool> changes(const HandActivity &a) {
  std::vector<bool> out(a.rows(), false);
  for (int t = 1; t < a.rows(); ++t)
    for (int r = 0; r < a.cols(); ++r)
      out[t] = out[t] || (a(t, r) != a(t - 1, r));
  return out;
}
std::vector<V> centers(const HandAnchors &a, const Mat &F) {
  std::vector<V> out(a.size(), V::Zero());
  for (int t = 0; t < int(a.size()); ++t) {
    double w[18];
    for (int r = 0; r < 18; ++r)
      w[r] = a[t][r].active ? F(t, r) : 0.;
    if (!(pairwise(w, 18) > 0))
      for (int r = 0; r < 18; ++r)
        w[r] = a[t][r].active ? 1. : 0.;
    double total = std::max(pairwise(w, 18), 1e-300);
    for (int r = 0; r < 18; ++r)
      out[t] += w[r] * a[t][r].point;
    out[t] /= total;
  }
  return out;
}
using Row = std::vector<std::pair<int, double>>;
struct System {
  int n;
  std::vector<Row> rows;
  std::vector<double> b;
};
System system(const HandAnchors &a, const Mat &f0, const std::vector<V> &center,
              const HandForceBalance &c) {
  int T = a.size();
  Eigen::MatrixXi id = Eigen::MatrixXi::Constant(T, 18, -1);
  HandActivity act(T, 18);
  System out{0, {}, {}};
  for (int t = 0; t < T; ++t)
    for (int r = 0; r < 18; ++r) {
      act(t, r) = a[t][r].active;
      if (act(t, r))
        id(t, r) = out.n++;
    }
  auto row = [&](Row v, double b) {
    std::sort(v.begin(), v.end());
    out.rows.push_back(std::move(v));
    out.b.push_back(b);
  };
  for (int t = 0; t < T; ++t)
    for (int r = 0; r < 18; ++r)
      if (act(t, r))
        row({{id(t, r), c.deviation_weight}}, c.deviation_weight * f0(t, r));
  auto cut = changes(act);
  for (int t = 0; t < T - 1; ++t)
    for (int r = 0; r < 18; ++r)
      if (act(t, r) && act(t + 1, r) && !cut[t + 1])
        row({{id(t + 1, r), c.smooth_weight}, {id(t, r), -c.smooth_weight}},
            c.smooth_weight * (f0(t + 1, r) - f0(t, r)));
  for (int t = 0; t < T; ++t) {
    Row v;
    double w[18];
    for (int r = 0; r < 18; ++r) {
      w[r] = act(t, r) ? f0(t, r) : 0.;
      if (act(t, r))
        v.emplace_back(id(t, r), c.total_weight);
    }
    if (!v.empty())
      row(v, c.total_weight * pairwise(w, 18));
  }
  for (int group = 0; group < 2; ++group)
    for (int axis = 0; axis < 3; ++axis)
      for (int t = 0; t < T; ++t) {
        int count = 0;
        for (int r = 0; r < 18; ++r)
          count += act(t, r);
        if (count < c.min_contacts)
          continue;
        Row v;
        for (int r = 0; r < 18; ++r)
          if (act(t, r)) {
            V coeff =
                group ? (a[t][r].point - center[t]).cross(a[t][r].direction) /
                            c.torque_length
                      : a[t][r].direction;
            v.emplace_back(id(t, r),
                           (group ? c.torque_weight : c.force_weight) *
                               coeff[axis]);
          }
        row(v, 0.);
      }
  return out;
}
// Original dense BVLS fallback, lower bound 0 and upper bound +inf.
std::pair<Vec, bool> bvls(const System &s) {
  Mat A = Mat::Zero(s.rows.size(), s.n);
  Vec b(s.b.size());
  for (int i = 0; i < int(s.rows.size()); ++i) {
    b[i] = s.b[i];
    for (auto [j, v] : s.rows[i])
      A(i, j) = v;
  }
  Vec x = hand_numpy::least_squares(A, b);
  if ((x.array() >= 0).all())
    return {x, true};
  std::vector<bool> bound(s.n);
  for (int i = 0; i < s.n; ++i) {
    bound[i] = x[i] <= 0;
    if (bound[i])
      x[i] = 0.;
  }
  auto solve = [&](const std::vector<int> &ids) {
    Mat F(A.rows(), ids.size());
    for (size_t j = 0; j < ids.size(); ++j)
      F.col(j) = A.col(ids[j]);
    Vec fixed = x;
    for (int i : ids)
      fixed[i] = 0.;
    return hand_numpy::least_squares(F, b - A * fixed);
  };
  auto free_ids = [&]() {
    std::vector<int> ids;
    for (int i = 0; i < s.n; ++i)
      if (!bound[i])
        ids.push_back(i);
    return ids;
  };
  for (;;) {
    auto ids = free_ids();
    if (ids.empty())
      break;
    Vec z = solve(ids);
    bool violated = false;
    for (size_t j = 0; j < ids.size(); ++j) {
      int i = ids[j];
      if (z[j] < 0) {
        x[i] = 0.;
        bound[i] = true;
        violated = true;
      } else
        x[i] = z[j];
    }
    if (!violated)
      break;
  }
  Vec residual = A * x - b, g = A.transpose() * residual;
  double cost = .5 * residual.squaredNorm();
  for (int iter = 0; iter < s.n; ++iter) {
    double optimal = -INFINITY;
    int release = 0;
    double best = -INFINITY;
    for (int i = 0; i < s.n; ++i) {
      optimal = std::max(optimal, bound[i] ? -g[i] : std::abs(g[i]));
      double v = bound[i] ? -g[i] : 0.;
      if (v > best) {
        best = v;
        release = i;
      }
    }
    if (optimal < 1e-12)
      return {x, true};
    bound[release] = false;
    for (;;) {
      auto ids = free_ids();
      Vec z = solve(ids);
      int hit = -1;
      double alpha = INFINITY;
      for (size_t j = 0; j < ids.size(); ++j)
        if (z[j] < 0) {
          double a = -x[ids[j]] / (z[j] - x[ids[j]]);
          if (a < alpha) {
            alpha = a;
            hit = j;
          }
        }
      if (hit < 0) {
        for (size_t j = 0; j < ids.size(); ++j)
          x[ids[j]] = z[j];
        break;
      }
      for (size_t j = 0; j < ids.size(); ++j)
        x[ids[j]] = x[ids[j]] * (1 - alpha) + alpha * z[j];
      bound[ids[hit]] = true;
    }
    residual = A * x - b;
    double next = .5 * residual.squaredNorm();
    if (cost - next < 1e-12 * cost)
      return {x.cwiseMax(0.), true};
    cost = next;
    g = A.transpose() * residual;
  }
  return {x.cwiseMax(0.), false};
}
std::pair<Vec, bool> nonnegative(const System &s) {
  std::vector<std::map<int, double>> cols(s.n);
  Vec g = Vec::Zero(s.n);
  for (size_t r = 0; r < s.rows.size(); ++r) {
    for (auto [i, v] : s.rows[r]) {
      g[i] += v * s.b[r];
      for (auto [j, w] : s.rows[r])
        cols[j][i] += v * w;
    }
  }
  Vec diag(s.n);
  for (int j = 0; j < s.n; ++j)
    diag[j] = cols[j][j];
  std::vector<bool> free(s.n, true);
  for (int iter = 0; iter < 50; ++iter) {
    Vec x = Vec::Zero(s.n);
    std::vector<int> ids, inv(s.n, -1);
    for (int i = 0; i < s.n; ++i)
      if (free[i]) {
        inv[i] = ids.size();
        ids.push_back(i);
      }
    if (!ids.empty()) {
      umr::SparseSystem H;
      H.size = ids.size();
      H.colptr.push_back(0);
      std::vector<double> rhs;
      for (int j : ids) {
        rhs.push_back(g[j]);
        for (auto [i, v] : cols[j])
          if (free[i] && v != 0.) {
            H.rows.push_back(inv[i]);
            H.values.push_back(v);
          }
        H.colptr.push_back(H.values.size());
      }
      auto z = umr::sparse_solve(std::move(H), std::move(rhs), 1);
      for (size_t j = 0; j < ids.size(); ++j)
        x[ids[j]] = z[j];
    }
    Vec hx = Vec::Zero(s.n);
    for (int j = 0; j < s.n; ++j)
      for (auto [i, v] : cols[j])
        hx[i] += v * x[j];
    std::vector<bool> next(s.n);
    for (int i = 0; i < s.n; ++i)
      next[i] = x[i] - (hx[i] - g[i]) / diag[i] > 0.;
    if (next == free)
      return {x, true};
    free = std::move(next);
  }
  return bvls(s);
}
} // namespace
HandActivity postprocess_hand_activity(const HandActivity &a, double fps,
                                       const HandContactCleanup &c) {
  need(std::isfinite(fps) && fps > 0, "invalid contact fps");
  auto frames = [&](double v) {
    need(std::isfinite(v), "invalid cleanup duration");
    return int(std::nearbyint(v * fps));
  };
  int on = frames(c.min_on), off = frames(c.min_off),
      window = frames(c.onset_sync), pre = frames(c.pre_roll);
  auto out = blinks(a, on, off);
  std::vector<bool> any(a.rows());
  for (int t = 0; t < a.rows(); ++t)
    any[t] = out.row(t).any();
  for (auto [s, e] : runs(any)) {
    std::vector<std::pair<int, int>> group;
    int last = 0;
    for (int r = 0; r < a.cols(); ++r) {
      int first = s;
      while (first < e && !out(first, r))
        ++first;
      if (first < e && first - s <= window) {
        group.emplace_back(r, first);
        last = std::max(last, first);
      }
    }
    if (!c.sync_last) {
      for (auto [r, first] : group)
        for (int t = s; t < first; ++t)
          out(t, r) = true;
    } else if (group.size() > 1) {
      for (auto [r, first] : group) {
        bool all = true;
        for (int t = first; t <= last; ++t)
          all = all && out(t, r);
        if (first < last && all)
          for (int t = first; t < last; ++t)
            out(t, r) = false;
      }
    }
  }
  if (pre > 0) {
    auto before = out;
    for (int t = 0; t < a.rows(); ++t)
      for (int r = 0; r < a.cols(); ++r)
        if (before(t, r) && (t == 0 || !before(t - 1, r)))
          for (int k = std::max(0, t - pre); k < t; ++k)
            out(k, r) = true;
  }
  return blinks(out, 0, off);
}
Mat nominal_hand_forces(const Mat &raw, const HandActivity &act,
                        const HandForceBalance &c) {
  need(raw.rows() == act.rows() && raw.cols() == act.cols(),
       "force/activity dimensions");
  need(c.prior_window > 0 && c.prior_window % 2,
       "force prior window must be positive odd");
  std::vector<double> values;
  for (int t = 0; t < raw.rows(); ++t)
    for (int r = 0; r < raw.cols(); ++r)
      if (act(t, r))
        values.push_back(raw(t, r));
  double mean = values.empty()
                    ? 0.
                    : pairwise(values.data(), values.size()) / values.size();
  double gain = c.force_unit.value_or(mean > 0 ? c.nominal_force / mean : 1.);
  Mat f0 = Mat::Zero(raw.rows(), raw.cols());
  for (int t = 0; t < raw.rows(); ++t)
    for (int r = 0; r < raw.cols(); ++r)
      if (act(t, r))
        f0(t, r) = raw(t, r) * gain;
  Mat out = Mat::Zero(raw.rows(), raw.cols());
  auto cut = changes(act);
  for (int r = 0; r < raw.cols(); ++r) {
    std::vector<double> sum(raw.rows() + 1, 0.);
    for (int t = 0; t < raw.rows(); ++t)
      sum[t + 1] = sum[t] + f0(t, r);
    for (int t = 0; t < raw.rows();) {
      if (!act(t, r)) {
        ++t;
        continue;
      }
      int s = t++;
      while (t < raw.rows() && act(t, r) && !cut[t])
        ++t;
      int e = t;
      for (int k = s; k < e; ++k) {
        int h = std::min({c.prior_window / 2, k - s, e - 1 - k});
        out(k, r) = (sum[k + h + 1] - sum[k - h]) / (2 * h + 1);
      }
    }
  }
  return out;
}
HandBalancedForces balance_hand_forces(const HandAnchors &a,
                                       const HandForceBalance &c) {
  int T = a.size();
  Mat raw(T, 18);
  HandActivity act(T, 18);
  for (int t = 0; t < T; ++t)
    for (int r = 0; r < 18; ++r) {
      raw(t, r) = a[t][r].force;
      act(t, r) = a[t][r].active;
    }
  auto f0 = nominal_hand_forces(raw, act, c);
  HandBalancedForces out{a, true};
  for (auto &frame : out.anchors)
    for (auto &v : frame)
      v.force = 0.;
  std::vector<bool> any(T);
  for (int t = 0; t < T; ++t)
    any[t] = act.row(t).any();
  for (auto [s, e] : runs(any)) {
    HandAnchors grasp(a.begin() + s, a.begin() + e);
    Mat nominal = f0.middleRows(s, e - s), F = nominal;
    for (int k = 0; k < std::max(1, c.center_iterations); ++k) {
      auto sys = system(grasp, nominal, centers(grasp, F), c);
      auto [x, ok] = nonnegative(sys);
      out.converged &= ok;
      F.setZero();
      int i = 0;
      for (int t = s; t < e; ++t)
        for (int r = 0; r < 18; ++r)
          if (act(t, r))
            F(t - s, r) = x[i++];
    }
    for (int t = s; t < e; ++t)
      for (int r = 0; r < 18; ++r)
        out.anchors[t][r].force = F(t - s, r);
  }
  reconstruct(out.anchors);
  return out;
}
HandAnchors pressure_hand_forces(const HandAnchors &a, double scale) {
  need(scale > 0, "pressure calibration must be positive");
  auto out = a;
  for (auto &frame : out)
    for (auto &v : frame)
      v.force = scale * (v.active ? v.force : 0.);
  reconstruct(out);
  return out;
}
HandAnchors hand_anchors_from_weights(const PreparedHumanHand &h, const Mat &w,
                                      HandContactKind kind,
                                      const HandContactPipeline &cfg) {
  need(w.rows() == int(h.frames.size()) &&
           w.cols() == int(h.surface.regions.size()) && w.allFinite() &&
           (w.array() >= 0).all(),
       "source weights must be finite nonnegative [T,V]");
  Mat onehot = Mat::Zero(w.cols(), 18);
  for (int v = 0; v < w.cols(); ++v) {
    need(h.surface.regions[v] >= 0 && h.surface.regions[v] < 18,
         "invalid contact region");
    onehot(v, h.surface.regions[v]) = 1.;
  }
  HandActivity measured =
      hand_numpy::matmul(w, onehot).array() > cfg.min_weight;
  HandContactCleanup clean = cfg.cleanup.value_or(HandContactCleanup{});
  if (!cfg.cleanup && kind == HandContactKind::Video)
    clean.pre_roll = .1;
  auto active = postprocess_hand_activity(measured, h.fps, clean);
  auto anchors =
      extract_hand_anchors(h, w, cfg.smooth_window, cfg.min_weight, active);
  reconstruct(anchors); // replace(meta=postprocess)
  if (kind == HandContactKind::Pressure){
    anchors=pressure_hand_forces(anchors, cfg.pressure_scale);
  }else if (kind != HandContactKind::Video && kind != HandContactKind::Proximity)
    throw std::invalid_argument("invalid source kind");
  else anchors=balance_hand_forces(anchors, cfg.balance).anchors;
  reconstruct(anchors); // replace(meta=source_kind)
  if (cfg.episode_metadata)
    reconstruct(anchors); // clip_from_episode: ContactAnchors(meta=episode)
  return anchors;
}
} // namespace htmr::emr
