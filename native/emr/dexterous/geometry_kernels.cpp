// EMR 67ad41c geometry.mesh and robots.pad_geometry, double precision.
#include "geometry_backend.hpp"
#include "numpy_profile.hpp"
#include "production_geometry.hpp"
#include "umr/random.hpp"
#include "umr/sort.hpp"
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
#ifdef HTMR_HAND_SIMD_SORT
std::vector<size_t> hand_argsort_avx512(const std::vector<double> &);
#endif
namespace {
using V = Eigen::Vector3d;
void require(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
std::vector<size_t> reference_sort(const std::vector<double> &d) {
#ifdef HTMR_HAND_SIMD_SORT
  if (__builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") &&
      __builtin_cpu_supports("avx512vl") &&
      __builtin_cpu_supports("avx512bw") && __builtin_cpu_supports("avx512cd"))
    return hand_argsort_avx512(d);
#endif
  return umr::argsort(d);
}
double winding(const V &p, const HandMesh &m) {
  double sum = 0;
  for (auto &f : m.faces) {
    V a = m.vertices[f[0]] - p, b = m.vertices[f[1]] - p,
      c = m.vertices[f[2]] - p;
    double la = a.norm(), lb = b.norm(), lc = c.norm();
    double den =
        ((la * lb * lc + a.dot(b) * lc) + a.dot(c) * lb) + b.dot(c) * la;
    sum += 2 * std::atan2(a.dot(b.cross(c)), den);
  }
  return sum / (4 * std::numbers::pi);
}
HandSamples subset(const HandSamples &s, const std::vector<int> &ids) {
  HandSamples o;
  for (int i : ids) {
    o.points.push_back(s.points[i]);
    o.normals.push_back(s.normals[i]);
    if (!s.component.empty())
      o.component.push_back(s.component[i]);
  }
  return o;
}
} // namespace
std::vector<size_t> hand_numpy::argsort(const std::vector<double> &d) {
  return reference_sort(d);
}
std::vector<int> hand_voxel_indices(const HandPoints &p, double spacing) {
  require(spacing > 0, "nonpositive voxel spacing");
  std::vector<std::array<int64_t, 3>> cells;
  std::vector<double> d;
  std::vector<int> ids(p.size());
  std::iota(ids.begin(), ids.end(), 0);
  for (auto &v : p) {
    V s = v / spacing, c = s.array().floor();
    cells.push_back({int64_t(c[0]), int64_t(c[1]), int64_t(c[2])});
    d.push_back((s - c - V::Constant(.5)).norm());
  }
  std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
    return cells[a] != cells[b] ? cells[a] < cells[b] : d[a] < d[b];
  });
  std::vector<int> o;
  for (int i : ids)
    if (o.empty() || cells[i] != cells[o.back()])
      o.push_back(i);
  std::sort(o.begin(), o.end());
  return o;
}
HandSamples hand_sample_surface(const HandMesh &m, int count, int seed) {
  require(count >= 0 && !m.faces.empty(),
          "empty mesh or negative sample count");
  std::vector<double> cum;
  HandPoints normals;
  double area = 0;
  for (auto &f : m.faces) {
    for (int k = 0; k < 3; ++k)
      require(f[k] >= 0 && f[k] < int(m.vertices.size()), "mesh face index");
    // trimesh.triangles.cross uses consecutive edges (v1-v0, v2-v1),
    // including their signed-zero and rounding semantics.
    V cross = (m.vertices[f[1]] - m.vertices[f[0]])
                  .cross(m.vertices[f[2]] - m.vertices[f[1]]);
    double len = cross.norm();
    area += .5 * len;
    cum.push_back(area);
    // trimesh.util.unitize on the [F,3] array multiplies by the reciprocal.
    normals.push_back(len > 1e-13 ? V(cross * (1. / len)) : V::Zero());
  }
  require(area > 0, "zero-area mesh");
  umr::Pcg64 rng(seed);
  auto uniform = [&]() { return double(rng.next64() >> 11) * 0x1.0p-53; };
  std::vector<int> faces;
  for (int i = 0; i < count; ++i)
    faces.push_back(std::lower_bound(cum.begin(), cum.end(), uniform() * area) -
                    cum.begin());
  HandSamples out;
  for (int fi : faces) {
    double a = uniform(), b = uniform();
    if (a + b > 1) {
      a = std::abs(a - 1);
      b = std::abs(b - 1);
    }
    auto f = m.faces[fi];
    const auto &o = m.vertices[f[0]];
    out.points.push_back(
        ((m.vertices[f[1]] - o) * a + (m.vertices[f[2]] - o) * b) + o);
    out.normals.push_back(normals[fi]);
  }
  return out;
}
HandSamples hand_sample_union(const std::vector<HandMesh> &meshes,
                              double spacing, int cap, int seed) {
  require(!meshes.empty() && spacing > 0 && cap >= 0, "invalid surface union");
  for (;;) {
    HandSamples out;
    for (int k = 0; k < int(meshes.size()); ++k) {
      const auto &m = meshes[k];
      double area = 0;
      for (auto &f : m.faces)
        area += .5 * (m.vertices[f[1]] - m.vertices[f[0]])
                         .cross(m.vertices[f[2]] - m.vertices[f[1]])
                         .norm();
      auto s = hand_sample_surface(
          m, std::max(16, int(std::ceil(4 * area / (spacing * spacing)))),
          seed + k);
      s = subset(s, hand_voxel_indices(s.points, spacing));
      for (size_t i = 0; i < s.points.size(); ++i) {
        bool keep = true;
        V probe = s.points[i] + 3e-4 * s.normals[i];
        for (int j = 0; j < int(meshes.size()); ++j)
          if (j != k && winding(probe, meshes[j]) >= .5) {
            keep = false;
            break;
          }
        if (keep) {
          out.points.push_back(s.points[i]);
          out.normals.push_back(s.normals[i]);
          out.component.push_back(k);
        }
      }
    }
    auto idx = hand_voxel_indices(out.points, spacing);
    if (!cap || idx.size() <= size_t(cap))
      return subset(out, idx);
    spacing *= 1.05 * std::sqrt(double(idx.size()) / cap);
  }
}
HandPoints hand_fit_centerline(const HandSamples &s, const V &axis,
                               const V &palmar, const V &start, const V &end,
                               double band, int nodes) {
  require(s.points.size() == s.normals.size() && nodes >= 2 && band > 0,
          "invalid centerline input");
  V delta = end - start;
  double length = std::sqrt(geometry_backend::dot3(delta, delta));
  require(length > 0, "zero centerline length");
  using Row = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;
  Row points(s.points.size(), 3), normals(s.points.size(), 3);
  for (size_t i = 0; i < s.points.size(); ++i) {
    points.row(i) = s.points[i] - start;
    normals.row(i) = s.normals[i];
  }
  auto project = geometry_backend::project_rows;
  auto fronts = project(normals, palmar);
  int nfront = 0;
  for (int i = 0; i < fronts.size(); ++i)
    if (fronts[i] > 0)
      ++nfront;
  Row front_points(nfront, 3);
  int jfront = 0;
  for (int i = 0; i < fronts.size(); ++i)
    if (fronts[i] > 0)
      front_points.row(jfront++) = points.row(i);
  auto axial = project(front_points, axis),
       heights = project(front_points, palmar),
       laterals = project(front_points, V(axis.cross(palmar)));
  std::vector<std::pair<double, double>> all, selected;
  for (int i = 0; i < nfront; ++i) {
    double u = axial[i] / length, h = heights[i];
    all.emplace_back(u, h);
    if (std::abs(laterals[i]) <= band && u >= 0 && u <= 1)
      selected.emplace_back(u, h);
  }
  auto p = selected.size() < 2 ? all : selected;
  require(!p.empty(), "no front-facing centerline samples");
  std::stable_sort(p.begin(), p.end(), [&](auto a, auto b) {
    auto i = std::floor(a.first * length / band),
         j = std::floor(b.first * length / band);
    return i != j ? i < j : a.second > b.second;
  });
  std::vector<std::pair<double, double>> profile;
  for (auto v : p)
    if (profile.empty() || std::floor(v.first * length / band) !=
                               std::floor(profile.back().first * length / band))
      profile.push_back(v);
  HandPoints out;
  for (int i = 0; i < nodes; ++i) {
    double u = double(i) / (nodes - 1), h;
    auto hi = std::upper_bound(profile.begin(), profile.end(), u,
                               [](double a, auto b) { return a < b.first; });
    if (hi == profile.begin())
      h = hi->second;
    else if (hi == profile.end())
      h = profile.back().second;
    else {
      auto lo = hi - 1;
      h = u == lo->first ? lo->second
                         : lo->second + ((hi->second - lo->second) /
                                         (hi->first - lo->first)) *
                                            (u - lo->first);
    }
    out.push_back((start + u * (end - start)) + h * palmar);
  }
  return out;
}
std::pair<V, V> hand_pad_apex(const HandSamples &s,
                              const std::vector<bool> &cone, const V &axis,
                              const V &palmar,
                              const HandGeometryParameters &p) {
  require(!s.points.empty() && s.points.size() == cone.size(),
          "invalid apex input");
  double lo = INFINITY, hi = -INFINITY;
  for (auto &v : s.points) {
    lo = std::min(lo, v.dot(axis));
    hi = std::max(hi, v.dot(axis));
  }
  double height = -INFINITY;
  std::vector<int> cand;
  for (int i = 0; i < int(s.points.size()); ++i)
    if (cone[i] &&
        s.points[i].dot(axis) >= hi - p.apex_distal_fraction * (hi - lo)) {
      cand.push_back(i);
      height = std::max(height, s.points[i].dot(palmar));
    }
  std::vector<int> plateau;
  V center = V::Zero();
  for (int i : cand)
    if (s.points[i].dot(palmar) >= height - p.apex_plateau_tol) {
      plateau.push_back(i);
      center += s.points[i];
    }
  require(!plateau.empty(), "empty palmar distal window");
  center /= plateau.size();
  int idx = plateau.front();
  double best = INFINITY;
  for (int i : plateau) {
    double d = (s.points[i] - center).norm();
    if (d < best) {
      best = d;
      idx = i;
    }
  }
  V n = V::Zero();
  int count = 0;
  for (int i = 0; i < int(s.points.size()); ++i)
    if (cone[i] && (s.points[i] - s.points[idx]).norm() <= p.belly_radius) {
      n += s.normals[i];
      ++count;
    }
  n /= count;
  require(n.norm() > 0, "zero belly normal");
  return {s.points[idx], n / n.norm()};
}
std::vector<Eigen::Matrix3d> hand_shape_operators(const HandSamples &s, int k) {
  require(s.points.size() == s.normals.size() && k > 0, "invalid shape input");
  int N = s.points.size();
  std::vector<Eigen::Matrix3d> out;
  for (int i = 0; i < N; ++i) {
    std::vector<int> ids(N);
    std::iota(ids.begin(), ids.end(), 0);
    std::vector<double> d(N);
    for (int j = 0; j < N; ++j)
      d[j] = j == i ? INFINITY : (s.points[j] - s.points[i]).norm();
    auto original_order = reference_sort(d);
    for (int j = 0; j < N; ++j)
      ids[j] = original_order[j];
    Eigen::Matrix3d A = Eigen::Matrix3d::Zero(), B = A;
    for (int j = 0; j < std::min(k, N); ++j) {
      V ds = s.points[ids[j]] - s.points[i],
        dn = s.normals[ids[j]] - s.normals[i];
      A += ds * ds.transpose();
      B += dn * ds.transpose();
    }
    A.diagonal().array() += 1e-10;
    Eigen::Matrix3d pt =
        Eigen::Matrix3d::Identity() - s.normals[i] * s.normals[i].transpose();
    out.push_back(hand_numpy::matmul3(
        hand_numpy::matmul3(pt,
                            hand_numpy::matmul3(B, hand_numpy::inverse3(A))),
        pt));
  }
  return out;
}
} // namespace htmr::emr
