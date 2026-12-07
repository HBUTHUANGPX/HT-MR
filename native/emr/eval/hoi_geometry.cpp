#include "hoi_geometry.hpp"
#include "emr/config/registry.hpp"
#include "emr/hoi/robot_composition.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <libqhull_r/qhull_ra.h>
#include <limits>
#include <mujoco/mujoco.h>
#include <numeric>
#include <openssl/sha.h>
#include <regex>
#include <sstream>

namespace htmr::emr::eval::hoi_eval {
namespace {
using V = Eigen::Vector3d;
using I = Eigen::Vector3i;
void need(bool ok, const std::string &message) {
  if (!ok)
    throw std::invalid_argument("HOI geometry: " + message);
}
size_t index(const I &n, int x, int y, int z) {
  return (size_t(x) * n[1] + y) * n[2] + z;
}
size_t count(const I &n) {
  size_t out = 1;
  for (int k = 0; k < 3; ++k) {
    need(n[k] > 0 && out <= SIZE_MAX / size_t(n[k]), "grid size");
    out *= n[k];
  }
  return out;
}
float interpolate(const std::vector<float> &a, const I &n, V p) {
  I lo, hi;
  V w;
  for (int k = 0; k < 3; ++k) {
    p[k] = std::clamp(p[k], 0., double(n[k] - 1));
    lo[k] = int(std::floor(p[k]));
    hi[k] = std::min(lo[k] + 1, n[k] - 1);
    w[k] = p[k] - lo[k];
  }
  double out = 0;
  for (int x = 0; x < 2; ++x)
    for (int y = 0; y < 2; ++y)
      for (int z = 0; z < 2; ++z) {
        double c = a[index(n, x ? hi[0] : lo[0], y ? hi[1] : lo[1],
                           z ? hi[2] : lo[2])];
        c *= x ? w[0] : 1 - w[0];
        c *= y ? w[1] : 1 - w[1];
        c *= z ? w[2] : 1 - w[2];
        out += c;
      }
  // scipy.ndimage preserves the float32 grid dtype at interpolation output.
  return float(out);
}
double area(const HandMesh &m) {
  double a = 0;
  for (auto f : m.faces)
    a += .5 * (m.vertices[f[1]] - m.vertices[f[0]])
                  .cross(m.vertices[f[2]] - m.vertices[f[1]])
                  .norm();
  return a;
}
HandPoints sphere_vertices() {
  constexpr double a = .5257311121191336, b = .85065080835204;
  HandPoints v{{-a, b, 0}, {a, b, 0}, {-a, -b, 0}, {a, -b, 0},
               {0, -a, b}, {0, a, b}, {0, -a, -b}, {0, a, -b},
               {b, 0, -a}, {b, 0, a}, {-b, 0, -a}, {-b, 0, a}};
  std::vector<I> faces{{0, 11, 5},  {0, 5, 1},  {0, 1, 7},  {0, 7, 10},
                       {0, 10, 11}, {1, 5, 9},  {5, 11, 4}, {11, 10, 2},
                       {10, 7, 6},  {7, 1, 8},  {3, 9, 4},  {3, 4, 2},
                       {3, 2, 6},   {3, 6, 8},  {3, 8, 9},  {4, 9, 5},
                       {2, 4, 11},  {6, 2, 10}, {8, 6, 7},  {9, 8, 1}};
  for (int iteration = 0; iteration < 2; ++iteration) {
    // Trimesh unique_rows packs two int64 columns with column 1 high.
    std::map<std::pair<int, int>, int> edges;
    for (auto f : faces)
      for (int j = 0; j < 3; ++j)
        edges[{std::max(f[j], f[(j + 1) % 3]),
               std::min(f[j], f[(j + 1) % 3])}] = 0;
    for (auto &[e, i] : edges) {
      i = int(v.size());
      v.push_back((v[e.first] + v[e.second]) * .5);
    }
    std::vector<I> next;
    for (auto f : faces) {
      int mid[3];
      for (int j = 0; j < 3; ++j)
        mid[j] = edges.at(
            {std::max(f[j], f[(j + 1) % 3]), std::min(f[j], f[(j + 1) % 3])});
      next.push_back({f[0], mid[0], mid[2]});
      next.push_back({mid[0], f[1], mid[1]});
      next.push_back({mid[2], mid[1], f[2]});
      next.push_back({mid[0], mid[1], mid[2]});
    }
    faces = std::move(next);
    for (auto &p : v) {
      double length = p.norm();
      V unit = p / length;
      p += unit * (1. - length);
    }
  }
  return v;
}
HandMesh convex_mesh(const HandPoints &points) {
  need(points.size() >= 4, "hull needs four points");
  auto build = [&](const char *options) -> std::optional<HandMesh> {
    std::vector<double> xyz;
    for (auto &p : points)
      for (int k = 0; k < 3; ++k)
        xyz.push_back(p[k]);
    qhT state;
    qhT *qh = &state;
    qh_zero(qh, stderr);
    struct Cleanup {
      qhT *q;
      ~Cleanup() {
        qh_freeqhull(q, !qh_ALL);
        int a, b;
        qh_memfreeshort(q, &a, &b);
      }
    } cleanup{qh};
    std::vector<char> flags(options, options + std::strlen(options) + 1);
    if (qh_new_qhull(qh, 3, int(points.size()), xyz.data(), False, flags.data(),
                     nullptr, stderr))
      return {};
    qh_triangulate(qh);
    std::set<int> ids;
    vertexT *vertex;
    FORALLvertices ids.insert(qh_pointid(qh, vertex->point));
    HandMesh mesh;
    std::map<int, int> remap;
    for (int id : ids) {
      remap[id] = int(mesh.vertices.size());
      mesh.vertices.push_back(points[id]);
    }
    facetT *facet;
    FORALLfacets {
      need(qh_setsize(qh, facet->vertices) == 3, "nontriangular hull facet");
      I f;
      for (int j = 0; j < 3; ++j) {
        auto *v = static_cast<vertexT *>(SETelem_(facet->vertices, j));
        f[j] = remap.at(qh_pointid(qh, v->point));
      }
      V cross = (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                    .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]]);
      if (cross.norm() > 1e-13)
        mesh.faces.push_back(f);
    }
    V centroid = V::Zero();
    double total = 0;
    for (auto f : mesh.faces) {
      double a = .5 * (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                          .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]])
                          .norm();
      centroid +=
          a *
          ((mesh.vertices[f[0]] + mesh.vertices[f[1]] + mesh.vertices[f[2]]) /
           3.);
      total += a;
    }
    need(total > 0, "degenerate convex hull");
    centroid /= total;
    for (auto &f : mesh.faces) {
      V cross = (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                    .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]]);
      V center =
          (mesh.vertices[f[0]] + mesh.vertices[f[1]] + mesh.vertices[f[2]]) /
          3.;
      if (cross.dot(center - centroid) < 0)
        std::swap(f[0], f[2]);
    }
    // Trimesh process=True merges vertices at 1e-8, preserving first
    // occurrence.
    std::map<std::array<int64_t, 3>, int> merged;
    HandPoints compact;
    std::vector<int> mapping(mesh.vertices.size());
    for (size_t i = 0; i < mesh.vertices.size(); ++i) {
      std::array<int64_t, 3> key;
      for (int k = 0; k < 3; ++k)
        key[k] = int64_t(std::nearbyint(mesh.vertices[i][k] * 1e8));
      auto [it, inserted] = merged.emplace(key, int(compact.size()));
      if (inserted)
        compact.push_back(mesh.vertices[i]);
      mapping[i] = it->second;
    }
    for (auto &f : mesh.faces)
      for (int k = 0; k < 3; ++k)
        f[k] = mapping[f[k]];
    mesh.vertices = std::move(compact);
    return mesh;
  };
  auto mesh = build("qhull Qt QbB Pp");
  if (!mesh)
    mesh = build("qhull Qt QJ");
  need(bool(mesh), "convex hull failed");
  return std::move(*mesh);
}

std::vector<double> edt(const std::vector<uint8_t> &mask, const I &shape) {
  std::vector<double> d(mask.size());
  bool zero = false;
  for (size_t i = 0; i < d.size(); ++i) {
    d[i] = mask[i] ? INFINITY : 0;
    zero |= !mask[i];
  }
  if (!zero) {
    for (int x = 0; x < shape[0]; ++x)
      for (int y = 0; y < shape[1]; ++y)
        for (int z = 0; z < shape[2]; ++z)
          d[index(shape, x, y, z)] = std::sqrt(double(x + 1) * (x + 1) +
                                               double(y) * y + double(z) * z);
    return d;
  }
  for (int axis = 0; axis < 3; ++axis) {
    int n = shape[axis], a = (axis + 1) % 3, b = (axis + 2) % 3;
    std::vector<int> v(n);
    std::vector<double> z(n + 1), f(n), out(n);
    for (int ia = 0; ia < shape[a]; ++ia)
      for (int ib = 0; ib < shape[b]; ++ib) {
        I p;
        p[a] = ia;
        p[b] = ib;
        for (int j = 0; j < n; ++j) {
          p[axis] = j;
          f[j] = d[index(shape, p[0], p[1], p[2])];
        }
        int k = -1;
        for (int q = 0; q < n; ++q)
          if (std::isfinite(f[q])) {
            double s = -INFINITY;
            while (k >= 0) {
              s = ((f[q] + double(q) * q) - (f[v[k]] + double(v[k]) * v[k])) /
                  (2. * (q - v[k]));
              if (s > z[k])
                break;
              --k;
            }
            ++k;
            v[k] = q;
            z[k] = k ? s : -INFINITY;
            z[k + 1] = INFINITY;
          }
        if (k < 0)
          std::fill(out.begin(), out.end(), INFINITY);
        else {
          int t = 0;
          for (int q = 0; q < n; ++q) {
            while (z[t + 1] < q)
              ++t;
            out[q] = double(q - v[t]) * (q - v[t]) + f[v[t]];
          }
        }
        for (int j = 0; j < n; ++j) {
          p[axis] = j;
          d[index(shape, p[0], p[1], p[2])] = out[j];
        }
      }
  }
  for (double &v : d)
    v = std::sqrt(v);
  return d;
}

double dot(const V &a, const V &b) {
  return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
}
struct PointTree {
  const HandPoints &p;
  std::vector<int> ids;
  struct Node {
    V lo, hi;
    int a, b, left = -1, right = -1;
  };
  std::vector<Node> nodes;
  explicit PointTree(const HandPoints &points) : p(points), ids(p.size()) {
    std::iota(ids.begin(), ids.end(), 0);
    build(0, ids.size());
  }
  int build(int a, int b) {
    int n = nodes.size();
    Node node{p[ids[a]], p[ids[a]], a, b};
    for (int i = a + 1; i < b; ++i) {
      node.lo = node.lo.cwiseMin(p[ids[i]]);
      node.hi = node.hi.cwiseMax(p[ids[i]]);
    }
    nodes.push_back(node);
    if (b - a > 16) {
      int dim;
      (node.hi - node.lo).maxCoeff(&dim);
      int mid = (a + b) / 2;
      std::nth_element(ids.begin() + a, ids.begin() + mid, ids.begin() + b,
                       [&](int i, int j) { return p[i][dim] < p[j][dim]; });
      int left = build(a, mid), right = build(mid, b);
      nodes[n].left = left;
      nodes[n].right = right;
    }
    return n;
  }
  double bound(int n, const V &v) const {
    const auto &x = nodes[n];
    V d = V::Zero();
    for (int j = 0; j < 3; ++j)
      d[j] = std::max({x.lo[j] - v[j], v[j] - x.hi[j], 0.});
    return dot(d, d);
  }
  void query(int n, const V &v, double &best) const {
    const auto &x = nodes[n];
    if (bound(n, v) > best)
      return;
    if (x.left < 0) {
      for (int i = x.a; i < x.b; ++i) {
        V d = v - p[ids[i]];
        best = std::min(best, dot(d, d));
      }
      return;
    }
    int a = x.left, b = x.right;
    if (bound(a, v) > bound(b, v))
      std::swap(a, b);
    query(a, v, best);
    query(b, v, best);
  }
  double distance(const V &v) const {
    double best = INFINITY;
    query(0, v, best);
    return std::sqrt(best);
  }
};
double squared(const V &v) { return (v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]; }
void depth(HandCavitySolid &s) {
  auto d = edt(s.filled, s.shape);
  s.depth.resize(d.size());
  for (size_t i = 0; i < d.size(); ++i)
    s.depth[i] = float(std::max(0., (d[i] - 1.) * s.pitch));
}
void mark(HandCavitySolid &s, const V &p) {
  I idx;
  for (int j = 0; j < 3; ++j)
    idx[j] = int(std::clamp(std::nearbyint((p[j] - s.origin[j]) / s.pitch), 0.,
                            double(s.shape[j] - 1)));
  s.shell[index(s.shape, idx[0], idx[1], idx[2])] = 1;
}
// Match trimesh.remesh.subdivide_to_size: split all three edges of any
// overlong triangle, not only its overlong edges. Rasterization is order-free.
void subdivide(HandCavitySolid &s, const std::array<V, 3> &v, double edge,
               int iteration) {
  bool split = false;
  for (int j = 0; j < 3; ++j)
    split |= (v[j] - v[(j + 1) % 3]).norm() > edge;
  if (!split) {
    for (auto &p : v)
      mark(s, p);
    return;
  }
  need(iteration < 10, "original cavity subdivision max_iter exceeded");
  std::array<V, 3> mid;
  for (int j = 0; j < 3; ++j)
    mid[j] = (v[j] + v[(j + 1) % 3]) * .5;
  subdivide(s, {v[0], mid[0], mid[2]}, edge, iteration + 1);
  subdivide(s, {mid[0], v[1], mid[1]}, edge, iteration + 1);
  subdivide(s, {mid[2], mid[1], v[2]}, edge, iteration + 1);
  subdivide(s, {mid[0], mid[1], mid[2]}, edge, iteration + 1);
}
void right_grid(HandCavitySolid &s, const V &a, const V &f, const V &c,
                double step) {
  int nu = std::max(1, int(std::ceil(std::sqrt(squared(c - a)) / step))),
      nv = std::max(1, int(std::ceil(std::sqrt(squared(c - f)) / step)));
  mark(s, a);
  for (int i = 1; i <= nu; ++i)
    for (int j = 0; j <= nv; ++j) {
      double u = double(i) / nu, v = double(j) / nv;
      mark(s, (a + u * (f - a)) + (u * v) * (c - f));
    }
}
HandCavitySolid exact_cavity_solid(const HandMesh &m, double pitch) {
  need(!m.vertices.empty() && !m.faces.empty() && std::isfinite(pitch) &&
           pitch > 0,
       "cavity mesh/pitch");
  HandCavitySolid s;
  s.pitch = pitch;
  V lo = m.vertices[0], hi = lo;
  for (const auto &v : m.vertices) {
    need(v.allFinite(), "cavity finite vertices");
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  s.origin = lo.array() - 2 * pitch;
  hi.array() += 2 * pitch;
  for (int j = 0; j < 3; ++j) {
    double n = std::ceil((hi[j] - s.origin[j]) / pitch) + 1;
    need(n >= 2 && n < INT_MAX, "cavity shape overflow");
    s.shape[j] = int(n);
  }
  s.shell.assign(count(s.shape), 0);
  double edge = .5 * pitch, budget = 0;
  for (auto f : m.faces) {
    double longest = 0;
    for (int j = 0; j < 3; ++j) {
      need(f[j] >= 0 && size_t(f[j]) < m.vertices.size(), "cavity face index");
    }
    for (int j = 0; j < 3; ++j)
      longest = std::max(
          longest,
          std::sqrt(squared(m.vertices[f[j]] - m.vertices[f[(j + 1) % 3]])));
    budget += std::pow(4., std::ceil(std::log2(std::max(longest / edge, 1.))));
  }

  for (auto f : m.faces) {
    std::array<V, 3> v{m.vertices[f[0]], m.vertices[f[1]], m.vertices[f[2]]};
    if (budget <= 50000000.)
      subdivide(s, v, edge, 0);
    else {
      int k = 0;
      for (int j = 1; j < 3; ++j)
        if (squared(v[(j + 1) % 3] - v[j]) > squared(v[(k + 1) % 3] - v[k]))
          k = j;
      V d = v[(k + 1) % 3] - v[k];
      double dd = squared(d),
             t = dd > 0
                     ? std::clamp((v[(k + 2) % 3] - v[k]).dot(d) / dd, 0., 1.)
                     : 0.;
      V foot = v[k] + t * d;
      right_grid(s, v[k], foot, v[(k + 2) % 3], edge / std::sqrt(3.));
      right_grid(s, v[(k + 1) % 3], foot, v[(k + 2) % 3], edge / std::sqrt(3.));
    }
  }
  // scipy binary_fill_holes, default rank-one (six-neighbour) structure.
  std::vector<uint8_t> outside(s.shell.size());
  std::deque<I> todo;
  auto add = [&](I p) {
    size_t i = index(s.shape, p[0], p[1], p[2]);
    if (!s.shell[i] && !outside[i]) {
      outside[i] = 1;
      todo.push_back(p);
    }
  };
  for (int x = 0; x < s.shape[0]; ++x)
    for (int y = 0; y < s.shape[1]; ++y)
      for (int z = 0; z < s.shape[2]; ++z)
        if (x == 0 || y == 0 || z == 0 || x == s.shape[0] - 1 ||
            y == s.shape[1] - 1 || z == s.shape[2] - 1)
          add(I(x, y, z));
  while (!todo.empty()) {
    I p = todo.front();
    todo.pop_front();
    for (int j = 0; j < 3; ++j)
      for (int sign : {-1, 1}) {
        I n = p;
        n[j] += sign;
        if (n[j] >= 0 && n[j] < s.shape[j])
          add(n);
      }
  }
  for (size_t i = 0; i < s.shell.size(); ++i)
    s.shell[i] = !outside[i];
  s.solid_voxels = std::count(s.shell.begin(), s.shell.end(), uint8_t(1));
  std::vector<uint8_t> hits(s.shell.size());
  for (int axis = 0; axis < 3; ++axis) {
    int a = (axis + 1) % 3, b = (axis + 2) % 3;
    for (int ia = 0; ia < s.shape[a]; ++ia)
      for (int ib = 0; ib < s.shape[b]; ++ib)
        for (int sign : {1, -1}) {
          bool hit = false;
          I p;
          p[a] = ia;
          p[b] = ib;
          for (int t = 0; t < s.shape[axis]; ++t) {
            p[axis] = sign > 0 ? t : s.shape[axis] - 1 - t;
            size_t i = index(s.shape, p[0], p[1], p[2]);
            hit |= s.shell[i];
            hits[i] += hit;
          }
        }
  }
  s.filled = s.shell;
  for (size_t i = 0; i < s.filled.size(); ++i)
    if (!s.shell[i] && hits[i] >= 5) {
      s.filled[i] = 1;
      ++s.cavity_voxels;
    }
  depth(s);
  return s;
}
template <class T>
umr::Array array(const std::vector<T> &v, std::vector<size_t> shape,
                 const char *dtype) {
  std::vector<std::byte> bytes(v.size() * sizeof(T));
  if (!bytes.empty())
    std::memcpy(bytes.data(), v.data(), bytes.size());
  return umr::make_array(dtype, std::move(shape), false, std::move(bytes));
}
const umr::Array &field(const umr::Cache &c, const char *name) {
  for (auto &[k, v] : c)
    if (k == name)
      return v;
  throw std::invalid_argument(std::string("HOI SDF cache missing ") + name);
}
template <class T>
std::vector<T> values(const umr::Array &a, const char *dtype) {
  need(a.dtype == dtype && a.nbytes % sizeof(T) == 0, "SDF cache dtype");
  auto c = umr::contiguous_array(a);
  std::vector<T> out(c.nbytes / sizeof(T));
  if (!out.empty())
    std::memcpy(out.data(), c.data, c.nbytes);
  return out;
}
std::string cache_key(const HandMesh &m, bool cavity,
                      const std::optional<HandPoints> &pocket, double seed,
                      double radius) {
  std::string bytes = "htmr-hoi-object-sdf-v2-native-3";
  auto append = [&](const auto &x) {
    bytes.append(reinterpret_cast<const char *>(&x), sizeof(x));
  };
  append(cavity);
  bool handfree = cavity && pocket.has_value();
  append(handfree);
  size_t n = m.vertices.size();
  append(n);
  n = m.faces.size();
  append(n);
  for (auto &v : m.vertices)
    for (int k = 0; k < 3; ++k)
      append(v[k]);
  for (auto &f : m.faces)
    for (int k = 0; k < 3; ++k) {
      int64_t i = f[k];
      append(i);
    }
  if (handfree) {
    append(seed);
    append(radius);
    for (auto &v : *pocket)
      for (int k = 0; k < 3; ++k)
        append(v[k]);
  }
  unsigned char hash[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(),
         hash);
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (auto c : hash)
    out << std::setw(2) << int(c);
  return out.str();
}
int body_id(const mjModel &m, const std::string &name) {
  int id = mj_name2id(&m, mjOBJ_BODY, name.c_str());
  need(id >= 0, "missing body " + name);
  return id;
}
Eigen::Matrix3d rotation(const mjtNum *p) {
  return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(p);
}
V position(const mjtNum *p) { return Eigen::Map<const V>(p); }
} // namespace

Matrix hull_samples(const std::vector<SolePoint> &points, double spacing,
                    int cap, int seed) {
  need(spacing > 0 && cap >= 16 && !points.empty(), "hull sampling parameters");
  bool balls = std::any_of(points.begin(), points.end(),
                           [](auto &p) { return p.radius != 0; });
  HandPoints cloud;
  if (balls) {
    static const auto ball = sphere_vertices();
    for (auto &p : points)
      for (auto &v : ball)
        cloud.push_back(p.local + p.radius * v);
  } else
    for (auto &p : points)
      cloud.push_back(p.local);
  auto mesh = convex_mesh(cloud);
  double a = area(mesh);
  int n = int(std::clamp(a / (spacing * spacing), 16., double(cap)));
  auto samples = hand_sample_surface(mesh, 3 * n, seed).points;
  double radius = std::sqrt(a / (3 * n)), radius2 = radius * radius;
  std::vector<std::pair<int, int>> pairs;
  std::vector<int> degree(samples.size());
  for (int i = 0; i < int(samples.size()); ++i)
    for (int j = i + 1; j < int(samples.size()); ++j)
      if ((samples[i] - samples[j]).squaredNorm() <= radius2) {
        pairs.emplace_back(i, j);
        ++degree[i];
        ++degree[j];
      }
  std::vector<bool> keep(samples.size(), true);
  for (auto [i, j] : pairs)
    keep[degree[i] >= degree[j] ? i : j] = false;
  HandPoints selected;
  for (size_t i = 0; i < samples.size() && int(selected.size()) < n; ++i)
    if (keep[i])
      selected.push_back(samples[i]);
  selected.insert(selected.end(), mesh.vertices.begin(), mesh.vertices.end());
  Matrix out(selected.size(), 3);
  for (size_t i = 0; i < selected.size(); ++i)
    out.row(i) = selected[i].transpose();
  return out;
}
Eigen::VectorXd ObjectSDF::operator()(const Matrix &local) const {
  need(local.cols() == 3 && pitch > 0 && grid.size() == count(shape),
       "SDF query shape");
  Eigen::VectorXd out(local.rows());
  for (Eigen::Index i = 0; i < local.rows(); ++i) {
    V x = (local.row(i).transpose() - origin) / pitch, clipped;
    if (!x.allFinite()) {
      out[i] = std::numeric_limits<double>::quiet_NaN();
      continue;
    }
    for (int k = 0; k < 3; ++k)
      clipped[k] = std::clamp(x[k], 0., double(shape[k] - 1));
    out[i] = double(interpolate(grid, shape, clipped)) +
             ((x - clipped) * pitch).norm();
  }
  return out;
}
HandCavitySolid build_hoi_scoring_solid(const HandMesh &mesh, double pitch) {
  return exact_cavity_solid(mesh, pitch);
}
Eigen::VectorXd box_sdf(const V &half, const Matrix &local) {
  need(local.cols() == 3, "box query shape");
  Eigen::VectorXd out(local.rows());
  for (Eigen::Index i = 0; i < local.rows(); ++i) {
    V q = local.row(i).transpose().cwiseAbs() - half;
    out[i] = q.cwiseMax(0.).norm() + std::min(q.maxCoeff(), 0.);
  }
  return out;
}
ObjectSDF ObjectSDF::build(const HandMesh &mesh, bool cavity,
                           const std::string &label,
                           const std::filesystem::path &cache_root,
                           const std::optional<HandPoints> &pocket, double seed,
                           double radius) {
  need(!mesh.vertices.empty() && !mesh.faces.empty(), "empty object mesh");
  for (auto &v : mesh.vertices)
    need(v.allFinite(), "nonfinite mesh vertex");
  for (auto &f : mesh.faces)
    for (int k = 0; k < 3; ++k)
      need(f[k] >= 0 && size_t(f[k]) < mesh.vertices.size(), "mesh face index");
  std::filesystem::path path;
  if (!cache_root.empty()) {
    std::string safe = label;
    for (char &c : safe)
      if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '_')
        c = '_';
    path = cache_root / "hoi" / "sdf" /
           (safe + "_native_" + cache_key(mesh, cavity, pocket, seed, radius) +
            ".npz");
    if (std::filesystem::is_regular_file(path)) {
      auto c = umr::load_cache(path);
      ObjectSDF out;
      auto org = values<double>(field(c, "origin"), "<f8"),
           p = values<double>(field(c, "pitch"), "<f8");
      need(org.size() == 3 && p.size() == 1, "SDF cache origin/pitch");
      out.origin = V(org[0], org[1], org[2]);
      out.pitch = p[0];
      auto &g = field(c, "grid");
      need(g.shape.size() == 3, "SDF cache rank");
      for (int k = 0; k < 3; ++k) {
        need(g.shape[k] <= INT_MAX, "SDF cache extent");
        out.shape[k] = int(g.shape[k]);
      }
      out.grid = values<float>(g, "<f4");
      need(out.grid.size() == count(out.shape), "SDF cache size");
      out.info = Json::parse(umr::unicode_scalar_text(field(c, "info")));
      return out;
    }
  }
  ObjectSDF out;
  V lo = mesh.vertices[0], hi = lo;
  for (auto &p : mesh.vertices) {
    lo = lo.cwiseMin(p);
    hi = hi.cwiseMax(p);
  }
  out.origin = lo.array() - .03;
  for (int k = 0; k < 3; ++k) {
    double n = std::ceil((hi[k] + .03 - out.origin[k]) / out.pitch) + 1;
    need(n > 0 && n < INT_MAX, "SDF extent");
    out.shape[k] = int(n);
  }
  size_t size = count(out.shape);
  std::vector<double> distances(size);
  std::vector<uint8_t> far(size);
  int n =
      int(std::min(3000000., std::max(50000., area(mesh) / (.0004 * .0004))));
  auto surface = hand_sample_surface(mesh, n, 0).points;
  surface.insert(surface.end(), mesh.vertices.begin(), mesh.vertices.end());
  PointTree tree(surface);
  for (int x = 0; x < out.shape[0]; ++x)
    for (int y = 0; y < out.shape[1]; ++y)
      for (int z = 0; z < out.shape[2]; ++z) {
        size_t i = index(out.shape, x, y, z);
        V p = out.origin + out.pitch * V(x, y, z);
        double squared = .03 * .03;
        tree.query(0, p, squared);
        // cKDTree applies its strict upper bound before sqrt. A distance just
        // below band^2 can round to exactly band after sqrt; it is still near.
        far[i] = squared >= .03 * .03;
        distances[i] = std::sqrt(squared);
      }
  if (std::any_of(far.begin(), far.end(), [](auto f) { return f != 0; })) {
    auto distance = edt(far, out.shape);
    for (size_t i = 0; i < size; ++i)
      if (far[i])
        distances[i] = .03 + distance[i] * out.pitch;
  }
  auto solid = build_hoi_scoring_solid(mesh, .001);
  if (cavity && pocket) {
    auto report = carve_hand_cavity_pocket(solid, *pocket, seed, radius);
    out.info = {{"hand_points_in_air", report.hand_points_in_air},
                {"wall_distance_mm_max", report.wall_distance_mm_max},
                {"pocket_cm3", report.pocket_cm3}};
  }
  out.grid.resize(size);
  for (int x = 0; x < out.shape[0]; ++x)
    for (int y = 0; y < out.shape[1]; ++y)
      for (int z = 0; z < out.shape[2]; ++z) {
        size_t i = index(out.shape, x, y, z);
        V p = out.origin + out.pitch * V(x, y, z),
          s = (p - solid.origin) / solid.pitch;
        I ijk;
        bool valid = true, inside = true;
        for (int k = 0; k < 3; ++k) {
          double r = std::nearbyint(s[k]);
          valid &= r >= 0 && r < solid.shape[k];
          ijk[k] = int(r);
          inside &= s[k] >= 0 && s[k] <= solid.shape[k] - 1;
        }
        bool shell =
            valid && solid.shell[index(solid.shape, ijk[0], ijk[1], ijk[2])];
        double d = shell ? -distances[i] : distances[i];
        if (cavity && valid &&
            solid.filled[index(solid.shape, ijk[0], ijk[1], ijk[2])]) {
          double depth =
              inside ? std::max(
                           0., double(interpolate(solid.depth, solid.shape, s)))
                     : 0.;
          d = -std::max(shell ? distances[i] : 0., depth);
        }
        out.grid[i] = float(d);
      }
  if (!path.empty()) {
    std::filesystem::create_directories(path.parent_path());
    umr::save_cache(
        path,
        {{"origin", array<double>({out.origin[0], out.origin[1], out.origin[2]},
                                  {3}, "<f8")},
         {"pitch", array<double>({out.pitch}, {}, "<f8")},
         {"grid", array(out.grid,
                        {size_t(out.shape[0]), size_t(out.shape[1]),
                         size_t(out.shape[2])},
                        "<f4")},
         {"info", umr::unicode_scalar(out.info.dump())}},
        true);
  }
  return out;
}

RobotContext build_context(const std::filesystem::path &configs,
                           const std::filesystem::path &assets,
                           const std::string &robot,
                           std::shared_ptr<RobotModel> model) {
  RobotContext ctx;
  ctx.name = robot;
  std::filesystem::path path(robot);
  if (!std::filesystem::exists(path)) {
    if (path.extension().empty())
      path = std::filesystem::path("robots") / (robot + ".json");
    EmrRoots roots;
    roots.config = configs;
    path = resolve_emr_config(roots, path.generic_string());
  }
  std::ifstream stream(path);
  need(bool(stream), "cannot read HOI config");
  Json cfg;
  stream >> cfg;
  ctx.composition = hoi::compose_hoi_robot(path, configs, assets);
  ctx.mj = model ? std::move(model)
                 : std::make_shared<RobotModel>(configs, assets, robot);
  ctx.hand_cfg = load_hand_robot_spec(
      configs / "robots" / (ctx.composition.hand_name + ".json"), assets);
  ctx.hand_robot =
      prepare_hand_metrics_model(ctx.hand_cfg, HandMetricsPrecision::Float64);
  const auto &m = ctx.mj->mj_model();
  std::vector<std::pair<std::regex, std::string>> rules;
  if (cfg.contains("mirror") && cfg["mirror"].contains("rename")) {
    for (auto &r : cfg["mirror"]["rename"])
      rules.emplace_back(std::regex(r[0].get<std::string>()),
                         r[1].get<std::string>());
  } else
    rules.emplace_back(std::regex("^right_"), "left_");
  boost::property_tree::ptree urdf;
  boost::property_tree::read_xml(ctx.hand_cfg.urdf.string(), urdf);
  for (auto &[tag, link] : urdf.get_child("robot"))
    if (tag == "link") {
      std::string name = link.get<std::string>("<xmlattr>.name");
      for (int s = 0; s < 2; ++s) {
        auto side_name = name;
        if (s)
          for (auto &[pattern, replacement] : rules)
            side_name = std::regex_replace(side_name, pattern, replacement);
        int b = mj_name2id(&m, mjOBJ_BODY, side_name.c_str());
        if (b >= 0)
          ctx.hand_bodies[s].insert(b);
      }
    }
  for (int s = 0; s < 2; ++s)
    ctx.palm_body[s] = body_id(m, ctx.composition.palm_links[s]);
  std::vector<int> geoms(ctx.mj->evaluation_geoms().begin(),
                         ctx.mj->evaluation_geoms().end());
  geoms.insert(geoms.end(), ctx.mj->visual_geoms().begin(),
               ctx.mj->visual_geoms().end());
  for (int g : geoms)
    if (m.geom_type[g] == mjGEOM_MESH && m.geom_dataid[g] >= 0) {
      const char *name = mj_id2name(&m, mjOBJ_MESH, m.geom_dataid[g]);
      if (name && name == ctx.mj->head_mesh_name()) {
        ctx.head_geom = g;
        break;
      }
    }
  HandPoints local;
  std::vector<int> gids, kinds;
  auto append = [&](int g, int kind, double spacing, int cap, int seed) {
    Matrix p = hull_samples(ctx.mj->geometry_points(g), spacing, cap, seed);
    for (Eigen::Index i = 0; i < p.rows(); ++i) {
      local.push_back(p.row(i).transpose());
      gids.push_back(g);
      kinds.push_back(kind);
    }
  };
  for (int g : ctx.mj->evaluation_geoms()) {
    int side = -1;
    for (int s = 0; s < 2; ++s)
      if (ctx.hand_bodies[s].contains(m.geom_bodyid[g])) {
        side = s;
        break;
      }
    append(g, side < 0 ? 0 : 1 + side, side < 0 ? .003 : .0015,
           side < 0 ? 600 : 800, g);
  }
  if (ctx.head_geom >= 0 && !ctx.mj->evaluation_geoms().contains(ctx.head_geom))
    append(ctx.head_geom, 3, .003, 600, 0);
  ctx.samples_local.resize(local.size(), 3);
  ctx.samples_geom.resize(local.size());
  ctx.sample_kind.resize(local.size());
  for (size_t i = 0; i < local.size(); ++i) {
    ctx.samples_local.row(i) = local[i].transpose();
    ctx.samples_geom[i] = gids[i];
    ctx.sample_kind[i] = gids[i] == ctx.head_geom ? 3 : kinds[i];
  }
  ctx.extra["mirror"] = cfg.value("mirror", Json::object());
  return ctx;
}
FrameGeometry
eval_mj_frames(const Matrix &q, const std::vector<std::vector<Pose>> &poses,
               double scale, const std::vector<ObjectSDF> &sdfs,
               const std::array<std::vector<ObjectSDF>, 2> &hand_sdfs,
               const std::optional<std::vector<Pose>> &table, const V &center,
               const V &half, RobotContext &ctx) {
  const Eigen::Index T = q.rows(), P = sdfs.size();
  need(ctx.mj != nullptr, "missing robot model");
  need(poses.size() == size_t(T) && scale > 0 && std::isfinite(scale),
       "object poses/scale");
  if (table)
    need(table->size() == size_t(T), "table frame count");
  for (auto &p : poses)
    need(p.size() == size_t(P), "object part count");
  for (auto &s : hand_sdfs)
    need(s.empty() || s.size() == size_t(P), "hand SDF part count");
  auto &mj = *ctx.mj;
  const auto &m = mj.mj_model();
  auto &d = mj.mj_data();
  FrameGeometry out;
  for (int s = 0; s < 2; ++s) {
    out.hand_min[s] = Matrix::Constant(T, P, INFINITY);
    out.hand_min_filled[s] = Matrix::Constant(T, P, INFINITY);
    out.palm[s].resize(T);
  }
  out.hand_tab = Matrix::Zero(T, 2);
  out.foot_low = Matrix::Zero(T, 2);
  out.head = Matrix::Zero(T, 3);
  out.body_obj = out.body_tab = out.head_pen = out.floor =
      Eigen::VectorXd::Zero(T);
  out.head_min = Eigen::VectorXd::Constant(T, INFINITY);
  for (auto key : {"body", "hand_body", "hand_hand"})
    out.pen_cls[key] = Eigen::VectorXd::Zero(T);
  std::map<std::string, std::array<int, 2>> lids;
  for (auto key : {"shoulder_roll_link", "elbow_link", "wrist_roll_link",
                   "hip_roll_link", "knee_link", "ankle_roll_link"}) {
    for (int s = 0; s < 2; ++s) {
      lids[key][s] = body_id(m, std::string(s ? "right_" : "left_") + key);
      out.links[key][s] = Matrix::Zero(T, 3);
    }
  }
  int torso = body_id(m, "torso_link"), pelvis = mj.root_body();
  out.torso_R.resize(T);
  out.pelvis_R.resize(T);
  const auto feet = mj.foot_bodies();
  std::array<std::vector<int>, 2> foot, hand;
  std::vector<int> body, head;
  for (Eigen::Index i = 0; i < ctx.samples_local.rows(); ++i) {
    int kind = ctx.sample_kind[i], g = ctx.samples_geom[i];
    if (kind == 0 || kind == 3)
      body.push_back(i);
    if (kind == 3)
      head.push_back(i);
    if (kind == 1 || kind == 2)
      hand[kind - 1].push_back(i);
    for (int s = 0; s < 2; ++s)
      if (kind == 0 && m.geom_bodyid[g] == feet[s])
        foot[s].push_back(i);
  }
  need(!body.empty() && !hand[0].empty() && !hand[1].empty() &&
           !foot[0].empty() && !foot[1].empty(),
       "empty robot sample group");
  std::map<int, int> hand_of_body;
  for (int s = 0; s < 2; ++s)
    for (int b : ctx.hand_bodies[s])
      hand_of_body[b] = s;
  auto minimum = [](const Eigen::VectorXd &v, const std::vector<int> &ids) {
    double x = INFINITY;
    for (int i : ids)
      x = std::min(x, v[i]);
    return x;
  };
  for (Eigen::Index t = 0; t < T; ++t) {
    mj.set_qpos(q.row(t).transpose());
    Matrix X(ctx.samples_local.rows(), 3);
    for (Eigen::Index i = 0; i < X.rows(); ++i) {
      int g = ctx.samples_geom[i];
      X.row(i) = (rotation(d.geom_xmat + 9 * g) *
                      ctx.samples_local.row(i).transpose() +
                  position(d.geom_xpos + 3 * g))
                     .transpose();
    }
    out.floor[t] = std::max(0., -X.col(2).minCoeff());
    for (Eigen::Index j = 0; j < P; ++j) {
      const Pose &p = poses[t][j];
      Matrix local = (X.rowwise() - p.topRightCorner<3, 1>().transpose()) *
                     p.topLeftCorner<3, 3>() / scale;
      Eigen::VectorXd sd = sdfs[j](local) * scale;
      for (int s = 0; s < 2; ++s) {
        out.hand_min_filled[s](t, j) = minimum(sd, hand[s]);
        if (hand_sdfs[s].empty())
          out.hand_min[s](t, j) = out.hand_min_filled[s](t, j);
        else {
          Matrix h(hand[s].size(), 3);
          for (size_t i = 0; i < hand[s].size(); ++i)
            h.row(i) = local.row(hand[s][i]);
          out.hand_min[s](t, j) = hand_sdfs[s][j](h).minCoeff() * scale;
        }
      }
      out.body_obj[t] = std::max(out.body_obj[t], -minimum(sd, body));
      if (!head.empty()) {
        double h = minimum(sd, head);
        out.head_pen[t] = std::max(out.head_pen[t], -h);
        out.head_min[t] = std::min(out.head_min[t], h);
      }
    }
    if (table) {
      const Pose &p = (*table)[t];
      Matrix local = ((X.rowwise() - p.topRightCorner<3, 1>().transpose()) *
                      p.topLeftCorner<3, 3>())
                         .rowwise() -
                     center.transpose();
      auto sd = box_sdf(half, local);
      out.body_tab[t] = std::max(0., -minimum(sd, body));
      for (int s = 0; s < 2; ++s)
        out.hand_tab(t, s) = std::max(0., -minimum(sd, hand[s]));
    }
    for (int s = 0; s < 2; ++s) {
      double low = INFINITY;
      for (int i : foot[s])
        low = std::min(low, X(i, 2));
      out.foot_low(t, s) = low;
    }
    for (auto &[key, ids] : lids)
      for (int s = 0; s < 2; ++s)
        out.links[key][s].row(t) = position(d.xpos + 3 * ids[s]).transpose();
    out.torso_R[t] = rotation(d.xmat + 9 * torso);
    out.pelvis_R[t] = rotation(d.xmat + 9 * pelvis);
    if (ctx.head_geom >= 0)
      out.head.row(t) = position(d.geom_xpos + 3 * ctx.head_geom).transpose();
    for (int s = 0; s < 2; ++s) {
      int b = ctx.palm_body[s];
      auto &p = out.palm[s][t];
      p = Pose::Identity();
      p.topLeftCorner<3, 3>() = rotation(d.xmat + 9 * b);
      p.topRightCorner<3, 1>() = position(d.xpos + 3 * b);
    }
    mj_collision(&m, &d);
    std::set<std::string> seen;
    for (int i = 0; i < d.ncon; ++i) {
      const auto &c = d.contact[i];
      if (c.dist >= 0)
        continue;
      int g1 = c.geom1, g2 = c.geom2;
      if (mj.floor_geoms().contains(g1) || mj.floor_geoms().contains(g2) ||
          !mj.evaluation_geoms().contains(g1) ||
          !mj.evaluation_geoms().contains(g2))
        continue;
      int b1 = m.geom_bodyid[g1], b2 = m.geom_bodyid[g2];
      if (b1 > b2)
        std::swap(b1, b2);
      if (mj.excluded_body_pairs().contains({b1, b2}))
        continue;
      auto h1 = hand_of_body.find(b1), h2 = hand_of_body.find(b2);
      bool a = h1 != hand_of_body.end(), b = h2 != hand_of_body.end();
      if (a && b && h1->second == h2->second)
        continue;
      const char *cls = !a && !b ? "body" : a && b ? "hand_hand" : "hand_body";
      out.pen_cls[cls][t] = std::max(out.pen_cls[cls][t], -c.dist);
      const char *n1 = mj_id2name(&m, mjOBJ_BODY, b1),
                 *n2 = mj_id2name(&m, mjOBJ_BODY, b2);
      need(n1 && n2, "unnamed collision body");
      seen.insert(std::string(n1) + "|" + n2);
    }
    for (auto &key : seen)
      ++out.self_pairs[key];
  }
  return out;
}
} // namespace htmr::emr::eval::hoi_eval
