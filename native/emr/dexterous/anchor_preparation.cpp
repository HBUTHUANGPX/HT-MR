#include "human_preparation.hpp"
#include "numpy_profile.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
namespace htmr::emr {
namespace {
using V = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
V chart_to_world(const Mat&R,const V&v){V out;for(int k=0;k<3;++k)out[k]=detail::numpy_einsum3(R(k,0),R(k,1),R(k,2),v[0],v[1],v[2]);return out;}
V world_to_chart(const Mat &R, const V &v) {
#if defined(__linux__) && defined(__x86_64__)
  // NumPy einsum("tvc,tcd->tvd") and ("tcd,tc->td") reduce 0,1,2.
  // The reverse transform above has a different, 0,2,1 reduction context.
  V out;
  for (int k = 0; k < 3; ++k)
    out[k] = (v[0] * R(0, k) + v[1] * R(1, k)) + v[2] * R(2, k);
  return out;
#else
  return R.transpose() * v;
#endif
}
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
V norm(const V &v) { return v / std::max(v.norm(), 1e-12); }
std::pair<int, int> bounds(int r) {
  return r < 15 ? std::pair{1 + 4 * (r / 3) + r % 3, 2 + 4 * (r / 3) + r % 3}
                : std::pair{0, r == 17 ? 17 : 9};
}
Mat chart(const PreparedHumanHandFrame &h, int r) {
  V x = h.axes[r], z = norm(h.palmar[r] - h.palmar[r].dot(x) * x);
  Mat m;
  m.col(0) = x;
  m.col(1) = z.cross(x);
  m.col(2) = z;
  return m;
}
double div(double n, double d) { return n / (std::abs(d) > 1e-30 ? d : 1e-30); }
V closest(const V &p, const V &a, const V &b, const V &c) {
  V ab = b - a, ac = c - a, ap = p - a, bp = p - b, cp = p - c;
  double d1 = ab.dot(ap), d2 = ac.dot(ap), d3 = ab.dot(bp), d4 = ac.dot(bp),
         d5 = ab.dot(cp), d6 = ac.dot(cp), va = d3 * d6 - d5 * d4,
         vb = d5 * d2 - d1 * d6, vc = d1 * d4 - d3 * d2;
  V out = a + ab * div(vb, va + vb + vc) + ac * div(vc, va + vb + vc);
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0)
    out = b + (c - b) * div(d4 - d3, (d4 - d3) + (d5 - d6));
  if (vb <= 0 && d2 >= 0 && d6 <= 0)
    out = a + ac * div(d2, d2 - d6);
  if (d6 >= 0 && d5 <= d6)
    out = c;
  if (vc <= 0 && d1 >= 0 && d3 <= 0)
    out = a + ab * div(d1, d1 - d3);
  if (d3 >= 0 && d4 <= d3)
    out = b;
  if (d1 <= 0 && d2 <= 0)
    out = a;
  return out;
}
} // namespace
HandAnchors
extract_hand_anchors(const PreparedHumanHand &h, const Eigen::MatrixXd &w,
                     int window, double min_weight,
                     const std::optional<Eigen::ArrayXX<bool>> &activity,HandAnchorTrace*trace) {
  const int T = h.frames.size(), N = h.surface.regions.size();
  need(window >= 1 && window % 2 == 1 && min_weight >= 0,
       "invalid anchor smoothing/minimum weight");
  need(T > 0 && w.rows() == T && w.cols() == N && w.allFinite() &&
           (w.array() >= 0).all(),
       "invalid vertex weights");
  if (activity)
    need(activity->rows() == T && activity->cols() == 18,
         "activity dimensions");
  HandAnchors result(T);
  if(trace){for(auto*p:{&trace->centroid,&trace->smoothed,&trace->before_snap}){p->resize(T);for(auto&f:*p)for(auto&v:f)v.setZero();}}
  Eigen::MatrixXd onehot = Eigen::MatrixXd::Zero(N,18);
  for (int v=0;v<N;++v)onehot(v,h.surface.regions[v])=1.;
  const Eigen::MatrixXd totals=hand_numpy::matmul(w,onehot);
  V lo = h.surface.vertices[0].front(), hi = lo;
  for (auto &v : h.surface.vertices[0]) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  double min_area = 1e-12 * (hi - lo).squaredNorm();
  std::vector<bool> face_ok;
  for (auto &f : h.surface.faces) {
    auto &v = h.surface.vertices[0];
    face_ok.push_back((v[f[1]] - v[f[0]]).cross(v[f[2]] - v[f[0]]).norm() >
                      min_area);
  }
  for (int r = 0; r < 18; ++r) {
    std::vector<bool> target(T), measured(T);
    bool any = false;
    for (int t = 0; t < T; ++t) {
      target[t] = activity ? (*activity)(t, r) : totals(t, r) > min_weight;
      measured[t] = target[t] && totals(t, r) > min_weight;
      any |= target[t];
    }
    if (!any)
      continue;
    std::vector<int> faces, touch;
    for (int i = 0; i < int(h.surface.faces.size()); ++i)
      if (face_ok[i]) {
        auto f = h.surface.faces[i];
        int count = 0;
        for (int k = 0; k < 3; ++k)
          count += h.surface.regions[f[k]] == r;
        if (count == 3)
          faces.push_back(i);
        if (count)
          touch.push_back(i);
      }
    if (faces.empty())
      faces = touch;
    need(!faces.empty(),
         "active region has no nondegenerate surface triangles");
    Eigen::Matrix<double, Eigen::Dynamic, 7> values =
        Eigen::Matrix<double, Eigen::Dynamic, 7>::Zero(T, 7);
    for (int t = 0; t < T; ++t)
      if (measured[t]) {
        auto rot = chart(h.frames[t], r);
        V origin = h.frames[t].keypoints[bounds(r).first], centroid = V::Zero(),
          n = V::Zero();
        for (int v = 0; v < N; ++v)
          if (h.surface.regions[v] == r) {
            centroid += w(t, v) *
                        world_to_chart(rot, h.surface.vertices[t][v] - origin);
            n += w(t, v) * h.surface.normals[t][v];
          }
        centroid /= totals(t, r);
        V direction = n.norm() > 1e-9 * totals(t, r) ? norm(n) : V(rot.col(2));
        values.row(t).head<3>() = centroid;
        values.row(t).segment<3>(3) = world_to_chart(rot, direction);
        values(t, 6) = totals(t, r);
      }
    for (int start = 0; start < T;) {
      if (!target[start]) {
        ++start;
        continue;
      }
      int end = start;
      while (end < T && target[end])
        ++end;
      std::vector<int> known;
      for (int t = start; t < end; ++t)
        if (measured[t])
          known.push_back(t);
      need(!known.empty(), "contact run has no measured frame");
      for (int t = start; t < end; ++t)
        if (!measured[t]) {
          auto upper = std::upper_bound(known.begin(), known.end(), t);
          int b = upper == known.end() ? known.back() : *upper,
              a = upper == known.begin() ? known.front() : *(upper - 1);
          values.row(t) = a == b ? values.row(a).eval()
                                 : ((values.row(b) - values.row(a)) *
                                        (double(t - a) / (b - a)) +
                                    values.row(a))
                                       .eval();
        }
      // Cumulative sum over the complete timeline, as segment_moving_average.
      start = end;
    }
    std::vector<V> prefix(T + 1, V::Zero());
    if(trace)for(int t=0;t<T;++t)trace->centroid[t][r]=V(values.row(t).head<3>());
    for (int t = 0; t < T; ++t)
      prefix[t + 1] = prefix[t] + V(values.row(t).head<3>());
    for (int start = 0; start < T;) {
      if (!target[start]) {
        ++start;
        continue;
      }
      int end = start;
      while (end < T && target[end])
        ++end;
      for (int t = start; t < end; ++t) {
        int half = std::min({window / 2, t - start, end - 1 - t});
        V point = (prefix[t + half + 1] - prefix[t - half]) / (2 * half + 1);
        if(trace)trace->smoothed[t][r]=point;
        auto rot = chart(h.frames[t], r);
        V p = h.frames[t].keypoints[bounds(r).first] + chart_to_world(rot,point),
          best = V::Zero();
        double distance = INFINITY;
        if(trace)trace->before_snap[t][r]=p;
        for (int fi : faces) {
          auto f = h.surface.faces[fi];
          auto &v = h.surface.vertices[t];
          V c = closest(p, v[f[0]], v[f[1]], v[f[2]]);
          double d = (c - p).squaredNorm();
          if (d < distance) {
            distance = d;
            best = c;
          }
        }
        V direction = chart_to_world(rot,V(values.row(t).segment<3>(3)));
        if (direction.norm() < 1e-6)
          direction = rot.col(2);
        result[t][r] = {best, norm(direction), values(t, 6), true};
      }
      start = end;
    }
  }
  return result;
}
} // namespace htmr::emr
