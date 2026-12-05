// EMR 67ad41c contact.sources / pinned trimesh 5.2.2 proximity and ray semantics.
#include "contact_sources.hpp"
#include "numpy_profile.hpp"
#include "umr/random.hpp"
#include <algorithm>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <random>
#ifdef HTMR_HAND_RTREE
#include <spatialindex/capi/sidx_api.h>
#endif
#ifdef HTMR_HAND_MANIFOLD
#include <manifold/manifold.h>
#endif
namespace htmr::emr {
#ifdef HTMR_HAND_CONTACT_ATEN
std::vector<bool> hand_contact_winding(const HandPoints &, const HandMesh &);
#endif
namespace {
using V = Eigen::Vector3d;
constexpr double zero = 1e-13, merge = 1e-8;
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
double dot(const V &a, const V &b) {
  return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
}
double length(const V &a) { return std::sqrt(dot(a, a)); }
V normal(const V &a, const V &b, const V &c) {
  V n = (b - a).cross(c - b);
  double len = length(n);
  return len > zero ? V(n * (1. / len)) : V::Zero();
}
struct Topology {
  bool watertight = true;
  std::vector<std::vector<int>> components;
};
Topology topology(const HandMesh &m) {
  need(!m.vertices.empty() && !m.faces.empty(), "empty object mesh");
  for (auto &v : m.vertices)
    need(v.allFinite(), "nonfinite object vertex");
  std::map<std::pair<int, int>, std::vector<int>> edges;
  for (int f = 0; f < int(m.faces.size()); ++f)
    for (int j = 0; j < 3; ++j) {
      int a = m.faces[f][j], b = m.faces[f][(j + 1) % 3];
      need(a >= 0 && a < int(m.vertices.size()) && b >= 0 &&
               b < int(m.vertices.size()),
           "object face index");
      edges[std::minmax(a, b)].push_back(f);
    }
  Topology out;
  std::vector<int> parent(m.faces.size());
  std::iota(parent.begin(), parent.end(), 0);
  auto root = [&](int i) {
    while (i != parent[i]) {
      parent[i] = parent[parent[i]];
      i = parent[i];
    }
    return i;
  };
  for (auto &[e, fs] : edges) {
    out.watertight &= fs.size() == 2;
    if (fs.size() == 2) {
      int a = root(fs[0]), b = root(fs[1]);
      parent[b] = a;
    }
  }
  std::map<int, int> idx;
  for (int f = 0; f < int(m.faces.size()); ++f) {
    int r = root(f);
    if (!idx.count(r)) {
      idx[r] = out.components.size();
      out.components.emplace_back();
    }
    out.components[idx[r]].push_back(f);
  }
  return out;
}
HandMesh subset(const HandMesh &m, const std::vector<int> &fs) {
  std::set<int> used;
  for (int f : fs)
    for (int j = 0; j < 3; ++j)
      used.insert(m.faces[f][j]);
  std::map<int, int> index;
  HandMesh out;
  for (int i : used) {
    index[i] = out.vertices.size();
    out.vertices.push_back(m.vertices[i]);
  }
  for (int f : fs) {
    Eigen::Vector3i v;
    for (int j = 0; j < 3; ++j)
      v[j] = index.at(m.faces[f][j]);
    out.faces.push_back(v);
  }
  return out;
}
std::pair<V, V> bounds(const HandMesh &m) {
  V lo = m.vertices.front(), hi = lo;
  for (auto &v : m.vertices) {
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  return {lo, hi};
}
V closest(const V &p, const V &a, const V &b, const V &c) {
  V ab = b - a, ac = c - a, ap = p - a;
  double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if ((ab.array() == 0.).all()) {
    double d = dot(ac, ac), t = d > 0 ? dot(ap, ac) / d : 0.;
    return a + std::clamp(t, 0., 1.) * ac;
  }
  if (d1 < zero && d2 < zero)
    return a;
  V bp = p - b;
  double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 > -zero && d4 <= d3)
    return b;
  double vc = d1 * d4 - d3 * d2;
  if (vc < zero && d1 > -zero && d3 < zero)
    return a + (d1 / (d1 - d3)) * ab;
  V cp = p - c;
  double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 > -zero && d5 <= d6)
    return c;
  double vb = d5 * d2 - d1 * d6;
  if (vb < zero && d2 > -zero && d6 < zero)
    return a + (d2 / (d2 - d6)) * ac;
  double va = d3 * d6 - d5 * d4;
  if (va < zero && (d4 - d3) > -zero && (d5 - d6) > -zero)
    return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
  double den = 1. / (va + vb + vc);
  return a + ab * (vb * den) + ac * (vc * den);
}
#ifdef HTMR_HAND_RTREE
struct Stream {
  std::vector<std::array<double, 6>> box;
  size_t i = 0;
};
thread_local Stream *stream = nullptr;
int readNext(int64_t *id, double **lo, double **hi, uint32_t *dim,
             const uint8_t **data, size_t *n) {
  if (stream->i == stream->box.size())
    return -1;
  *id = stream->i;
  auto &b = stream->box[stream->i++];
  *lo = b.data();
  *hi = b.data() + 3;
  *dim = 3;
  *data = nullptr;
  *n = 0;
  return 0;
}
#endif
struct Query {
  const HandMesh &m;
  HandPoints normals;
  std::vector<int> referenced;
#ifdef HTMR_HAND_RTREE
  IndexH tree = nullptr;
#endif
  Query(const HandMesh &mesh) : m(mesh) {
    std::set<int> used;
    for (auto &f : m.faces) {
      normals.push_back(
          normal(m.vertices[f[0]], m.vertices[f[1]], m.vertices[f[2]]));
      for (int j = 0; j < 3; ++j)
        used.insert(f[j]);
    }
    referenced.assign(used.begin(), used.end());
#ifdef HTMR_HAND_RTREE
    Stream s;
    for (auto &f : m.faces) {
      V lo = m.vertices[f[0]], hi = lo;
      for (int j = 1; j < 3; ++j) {
        lo = lo.cwiseMin(m.vertices[f[j]]);
        hi = hi.cwiseMax(m.vertices[f[j]]);
      }
      s.box.push_back({lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]});
    }
    auto prop = IndexProperty_Create();
    IndexProperty_SetDimension(prop, 3);
    IndexProperty_SetIndexStorage(prop, RT_Memory);
    stream = &s;
    tree = Index_CreateWithStream(prop, readNext);
    stream = nullptr;
    IndexProperty_Destroy(prop);
    if (!tree)
      throw std::runtime_error("contact R-tree bulk load failed");
#else
    throw std::runtime_error(
        "triangle contact requires HTMR_DEXTEROUS_RTREE_ROOT native profile");
#endif
  }
  ~Query() {
#ifdef HTMR_HAND_RTREE
    if (tree)
      Index_Destroy(tree);
#endif
  }
  Query(const Query &) = delete;
  std::vector<int64_t> candidates(const V &p) const {
    double d = INFINITY;
    for (int v : referenced)
      d = std::min(d, dot(m.vertices[v] - p, m.vertices[v] - p));
    d = std::sqrt(d) + merge;
    V lo = p - V::Constant(d), hi = p + V::Constant(d);
#ifdef HTMR_HAND_RTREE
    int64_t *ids = nullptr;
    uint64_t count = 0;
    auto err = Index_Intersects_id(tree, lo.data(), hi.data(), 3, &ids, &count);
    if (err)
      throw std::runtime_error("contact R-tree query failed");
    std::vector<int64_t> out(ids, ids + count);
    Index_Free(ids);
    return out;
#else
    return {};
#endif
  }
  double distance(const V &p) const {
    auto ids = candidates(p);
    need(!ids.empty(), "no nearby object triangles");
    HandPoints points, vectors;
    std::vector<double> d;
    for (int i : ids) {
      auto f = m.faces[i];
      auto q = closest(p, m.vertices[f[0]], m.vertices[f[1]], m.vertices[f[2]]);
      points.push_back(q);
      vectors.push_back(p - q);
      d.push_back(dot(p - q, p - q));
    }
    auto order = hand_numpy::argsort(d);
    size_t a = order[0], b = order.size() > 1 ? order[1] : a, choose = a;
    if (d[b] - d[a] < merge && std::abs(d[a]) > merge &&
        std::abs(d[b]) > merge) {
      double da = dot(normals[ids[a]], vectors[a] / std::sqrt(d[a])),
             db = dot(normals[ids[b]], vectors[b] / std::sqrt(d[b]));
      if (db > da)
        choose = b;
    }
    return std::sqrt(d[choose]);
  }
  int rayHits(const V &p, const V &direction,
              const std::vector<int> &faces) const {
    std::set<std::array<int64_t, 3>> locations;
    for (int i : faces) {
      auto f = m.faces[i];
      V a = m.vertices[f[0]], ab = m.vertices[f[1]] - a,
        ac = m.vertices[f[2]] - a, n = normals[i];
      double den = dot(direction, n);
      if (!(std::abs(den) > 1e-5))
        continue;
      double d = dot(a - p, n) / den;
      V at = direction * d + p, w = at - a;
      double d00 = dot(ab, ab), d01 = dot(ab, ac), d02 = dot(ab, w),
             d11 = dot(ac, ac), d12 = dot(ac, w),
             inv = 1. / (d00 * d11 - d01 * d01),
             v = (d11 * d02 - d01 * d12) * inv,
             z = (d00 * d12 - d01 * d02) * inv, u = 1 - v - z;
      if (!(u > -zero && v > -zero && z > -zero && u < 1 + zero &&
            v < 1 + zero && z < 1 + zero && dot(at - p, direction) > -1e-6))
        continue;
      locations.insert({int64_t(std::nearbyint(at[0] * 1e8 - 1e-6)),
                        int64_t(std::nearbyint(at[1] * 1e8 - 1e-6)),
                        int64_t(std::nearbyint(at[2] * 1e8 - 1e-6))});
    }
    return locations.size();
  }
  std::vector<bool> contains(const HandPoints &points, const Topology &top,umr::Pcg64&rng) const {
    std::vector<bool>inside(points.size(),false);
    for (auto &fs : top.components) {
      V lo = V::Constant(INFINITY), hi = V::Constant(-INFINITY);
      for (int f : fs)
        for (int j = 0; j < 3; ++j) {
          auto v = m.vertices[m.faces[f][j]];
          lo = lo.cwiseMin(v);
          hi = hi.cwiseMax(v);
        }
      std::vector<int>broken;
      for(size_t k=0;k<points.size();++k){const auto&p=points[k];
      if (inside[k] || !(p.array() >= lo.array()).all() || !(p.array() <= hi.array()).all())continue;
      V dir(.4395064455, .617598629942, .652231566745);
      int a = rayHits(p, dir, fs), b = rayHits(p, -dir, fs);
      if (a % 2 == b % 2) {
        if (a % 2)
          inside[k]=true;
      } else if (a && b)
        broken.push_back(k);
      }
      if(!broken.empty()){
        V direction;for(int j=0;j<3;++j)direction[j]=double(rng.next64()>>11)*0x1.0p-53-.5;
        direction/=length(direction);
        for(int k:broken){int a=rayHits(points[k],direction,fs),b=rayHits(points[k],-direction,fs);if(a%2==b%2)inside[k]=a%2;}
      }
    }
    return inside;
  }
};
} // namespace
HandMesh hand_contact_solid_union(const HandMesh &m, bool *fallback) {
  if (fallback)
    *fallback = false;
  auto top = topology(m);
  if (!top.watertight || top.components.size() < 2)
    return m;
#ifdef HTMR_HAND_MANIFOLD
  std::vector<manifold::Manifold> parts;
  for (auto &fs : top.components) {
    auto part = subset(m, fs);
    manifold::MeshGL mesh;
    for (auto &v : part.vertices)
      for (int j = 0; j < 3; ++j)
        mesh.vertProperties.push_back(float(v[j]));
    for (auto &f : part.faces)
      for (int j = 0; j < 3; ++j)
        mesh.triVerts.push_back(f[j]);
    parts.emplace_back(mesh);
    if (parts.back().Status() != manifold::Manifold::Error::NoError ||
        parts.back().Volume() <= 0) {
      if (fallback)
        *fallback = true;
      return m;
    }
  }
  while (parts.size() > 1) {
    std::vector<manifold::Manifold> next;
    for (size_t i = 0; i + 1 < parts.size(); i += 2)
      next.push_back(parts[i] + parts[i + 1]);
    if (parts.size() % 2)
      next.push_back(parts.back());
    parts = std::move(next);
  }
  auto solid = parts.front().GetMeshGL();
  HandMesh out;
  for (size_t i = 0; i < solid.vertProperties.size(); i += solid.numProp)
    out.vertices.emplace_back(solid.vertProperties[i],
                              solid.vertProperties[i + 1],
                              solid.vertProperties[i + 2]);
  for (size_t i = 0; i < solid.triVerts.size(); i += 3)
    out.faces.emplace_back(solid.triVerts[i], solid.triVerts[i + 1],
                           solid.triVerts[i + 2]);
  if (!out.faces.empty() && topology(out).watertight)
    return out;
#endif
  if (fallback)
    *fallback = true;
  return m;
}
HandProximityResult
hand_proximity_contact(const std::vector<HandPoints> &vertices,
                       const std::vector<HandObjectBody> &bodies,
                       double threshold,std::optional<uint64_t> ray_retry_seed) {
  need(std::isfinite(threshold) && threshold >= 0,
       "invalid proximity threshold");
  need(!bodies.empty(), "need at least one object body");
  size_t T = vertices.size(), N = T ? vertices[0].size() : 0;
  for (auto &f : vertices) {
    need(f.size() == N, "inconsistent hand vertex count");
    for (auto &p : f)
      need(p.allFinite(), "nonfinite query point");
  }
  HandProximityResult out;
  std::random_device entropy;
  umr::Pcg64 rng=ray_retry_seed?umr::Pcg64(*ray_retry_seed):umr::Pcg64(std::vector<uint32_t>{entropy(),entropy(),entropy(),entropy()});
  out.signed_distance = Eigen::MatrixXd::Constant(T, N, INFINITY);
  for (auto &body : bodies) {
    auto ignored = topology(body.mesh);
    need(body.poses.empty() || body.poses.size() == T,
         "object pose frame count");
    bool fallback = false;
    auto solid = hand_contact_solid_union(body.mesh, &fallback);
    out.solid_union_fallback |= fallback;
    Query query(solid);
    auto top = topology(solid);
    auto [lo, hi] = bounds(body.mesh);
    HandPoints near;
    std::vector<std::pair<int, int>> index;
    for (int t = 0; t < int(T); ++t) {
      if (!body.poses.empty())
        need(body.poses[t].allFinite(), "nonfinite object pose");
      for (int v = 0; v < int(N); ++v) {
        V p = vertices[t][v];
        if (!body.poses.empty()) {
          V diff = p - body.poses[t].block<3, 1>(0, 3);
          for (int j = 0; j < 3; ++j)
            p[j] = dot(diff, body.poses[t].block<3, 1>(0, j));
        }
        if ((p.array() >= lo.array() - threshold).all() &&
            (p.array() <= hi.array() + threshold).all()) {
          near.push_back(p);
          index.emplace_back(t, v);
        }
      }
    }
    for (size_t start = 0; start < near.size(); start += 4096) {
      size_t count = std::min<size_t>(4096, near.size() - start);
      std::vector<bool> inside(count);
      if (top.watertight) {
        inside=query.contains(HandPoints(near.begin()+start,near.begin()+start+count),top,rng);
      } else {
        if (count * std::max<size_t>(1, solid.faces.size()) >= (1 << 26))
          throw std::runtime_error("large open-mesh winding region-grid branch "
                                   "is not yet implemented");
#ifdef HTMR_HAND_CONTACT_ATEN
        inside = hand_contact_winding(
            HandPoints(near.begin() + start, near.begin() + start + count),
            solid);
#else
        throw std::runtime_error(
            "open-mesh contact requires native ATen winding module");
#endif
      }
      for (size_t k = 0; k < count; ++k) {
        double d = query.distance(near[start + k]);
        if (inside[k])
          d = -d;
        auto [t, v] = index[start + k];
        out.signed_distance(t, v) = std::min(out.signed_distance(t, v), d);
      }
    }
  }
  out.weights = (out.signed_distance.array() <= threshold).cast<double>();
  return out;
}
} // namespace htmr::emr
