#include "head_evaluator.hpp"
#include "emr/dexterous/production_geometry.hpp"
#include <algorithm>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <mujoco/mujoco.h>
#include <set>
extern "C" {
#include <libqhull_r/qhull_ra.h>
}
#include "emr/human/poses.hpp"
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <regex>
namespace htmr::emr::hoi {
struct NativeHeadEvaluator::Impl {
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr,
                                                            mj_deleteModel};
  std::vector<int> collision, visual, supplement;
};
NativeHeadEvaluator::NativeHeadEvaluator(std::unique_ptr<Impl> p)
    : impl_(std::move(p)) {}
NativeHeadEvaluator::~NativeHeadEvaluator() = default;
NativeHeadEvaluator::NativeHeadEvaluator(NativeHeadEvaluator &&) noexcept =
    default;
NativeHeadEvaluator &
NativeHeadEvaluator::operator=(NativeHeadEvaluator &&) noexcept = default;
const mjModel_ &NativeHeadEvaluator::model() const { return *impl_->model; }
const std::vector<int> &NativeHeadEvaluator::collision_geoms() const {
  return impl_->collision;
}
const std::vector<int> &NativeHeadEvaluator::visual_geoms() const {
  return impl_->visual;
}
const std::vector<int> &NativeHeadEvaluator::supplement_geoms() const {
  return impl_->supplement;
}
std::vector<int> NativeHeadEvaluator::ordered_head_geoms() const {
  auto ids = impl_->collision;
  ids.insert(ids.end(), impl_->supplement.begin(), impl_->supplement.end());
  std::sort(ids.begin(), ids.end());
  ids.insert(ids.end(), impl_->visual.begin(), impl_->visual.end());
  return ids;
}
RobotHeadGeometry NativeHeadEvaluator::require_head(
    const std::string &torso, const std::string &mesh, const StandardHead &s,
    const Landmarks &l, const HeadAvoidanceOptions &o) const {
  auto ids = ordered_head_geoms();
  auto h = robot_head_from_mujoco(model(), torso, mesh, ids, s, l, o);
  if (!h)
    throw std::invalid_argument(
        "Required head mesh absent from evaluation model: " + mesh);
  return *h;
}

NativeHeadEvaluator load_head_evaluator(const std::filesystem::path &path,
                                        const umr::Value &cfg) {
  char error[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec)
    throw std::invalid_argument("Evaluator parse: " + std::string(error));
  if (path.extension() == ".urdf") {
    mjs_setString(spec->compiler.meshdir, "");
    spec->compiler.discardvisual = 0;
  }
  return NativeHeadEvaluator::from_spec(spec.get(), cfg);
}

NativeHeadEvaluator NativeHeadEvaluator::from_spec(mjSpec *raw,
                                                   const umr::Value &cfg) {
  auto spec = std::unique_ptr<mjSpec, void (*)(mjSpec *)>(raw, [](mjSpec *) {});
  auto root = cfg.find("root_link");
  if (!root || root->kind != umr::Value::Kind::String)
    throw std::invalid_argument("Evaluator root_link missing");
  std::string geometry = "collision";
  auto evaluation = cfg.find("evaluation");
  if (evaluation) {
    if (auto v = evaluation->find("geometry")) {
      if (v->kind != umr::Value::Kind::String)
        throw std::invalid_argument("Evaluator geometry must be string");
      geometry = v->text;
    }
  }
  if (geometry != "collision" && geometry != "visual_supplement")
    throw std::invalid_argument("Unknown evaluator geometry: " + geometry);
  auto body = mjs_findBody(spec.get(), root->text.c_str());
  if (!body)
    throw std::invalid_argument("Evaluator root body absent: " + root->text);
  bool free = false;
  for (auto e = mjs_firstChild(body, mjOBJ_JOINT, 0); e;
       e = mjs_nextChild(body, e, 0))
    if (mjs_asJoint(e)->type == mjJNT_FREE)
      free = true;
  if (!free)
    mjs_addFreeJoint(body);
  auto world = mjs_findBody(spec.get(), "world");
  if (!world)
    throw std::invalid_argument("Evaluator world missing");
  bool plane = false;
  for (auto e = mjs_firstChild(world, mjOBJ_GEOM, 0); e;
       e = mjs_nextChild(world, e, 0))
    if (mjs_asGeom(e)->type == mjGEOM_PLANE)
      plane = true;
  if (!plane) {
    auto g = mjs_addGeom(world, nullptr);
    mjs_setName(g->element, "floor");
    g->type = mjGEOM_PLANE;
    g->size[0] = 0;
    g->size[1] = 0;
    g->size[2] = .05;
  }
  std::set<std::string> used, visual_names;
  for (auto e = mjs_firstElement(spec.get(), mjOBJ_GEOM); e;
       e = mjs_nextElement(spec.get(), e)) {
    std::string name = mjs_getString(mjs_getName(e));
    if (!name.empty())
      used.insert(name);
  }
  int index = 0;
  for (auto e = mjs_firstElement(spec.get(), mjOBJ_GEOM); e;
       e = mjs_nextElement(spec.get(), e), ++index) {
    auto g = mjs_asGeom(e);
    if (g->type == mjGEOM_PLANE || g->contype || g->conaffinity)
      continue;
    std::string name = mjs_getString(mjs_getName(e));
    if (name.empty()) {
      name = "emr_visual_" + std::to_string(index);
      while (used.contains(name))
        name += "_";
      mjs_setName(e, name.c_str());
      used.insert(name);
    }
    visual_names.insert(name);
  }
  auto out = std::make_unique<NativeHeadEvaluator::Impl>();
  auto compile = [&]() {
    out->model.reset(mj_compile(spec.get(), nullptr));
    if (!out->model)
      throw std::invalid_argument("Evaluator compile: " +
                                  std::string(mjs_getError(spec.get())));
  };
  compile();
  auto ids = [&](const std::set<std::string> &names) {
    std::vector<int> result;
    for (int g = 0; g < out->model->ngeom; ++g) {
      auto name = mj_id2name(out->model.get(), mjOBJ_GEOM, g);
      if (name && names.contains(name))
        result.push_back(g);
    }
    return result;
  };
  auto collision = [&](int g) {
    auto &m = *out->model;
    return (m.geom_contype[g] || m.geom_conaffinity[g]) &&
           m.geom_type[g] != mjGEOM_PLANE;
  };
  auto visual = ids(visual_names);
  std::vector<int> supplement;
  if (geometry == "visual_supplement") {
    auto &m = *out->model;
    std::set<int> bodies;
    for (int g : visual)
      bodies.insert(m.geom_bodyid[g]);
    for (int b : bodies) {
      bool all_spheres = true;
      std::set<int> col_mesh;
      for (int g = 0; g < m.ngeom; ++g)
        if (m.geom_bodyid[g] == b && collision(g)) {
          all_spheres &= m.geom_type[g] == mjGEOM_SPHERE;
          if (m.geom_type[g] == mjGEOM_MESH)
            col_mesh.insert(m.geom_dataid[g]);
        }
      if (all_spheres)
        for (int g : visual)
          if (m.geom_bodyid[g] == b && m.geom_type[g] == mjGEOM_MESH &&
              !col_mesh.contains(m.geom_dataid[g]))
            supplement.push_back(g);
    }
    std::sort(supplement.begin(), supplement.end());
  }
  if (!supplement.empty()) {
    std::set<std::string> chosen;
    for (int g : supplement) {
      const char *n = mj_id2name(out->model.get(), mjOBJ_GEOM, g);
      if (!n)
        throw std::invalid_argument("Unnamed supplement geom");
      chosen.insert(n);
    }
    for (auto e = mjs_firstElement(spec.get(), mjOBJ_GEOM); e;
         e = mjs_nextElement(spec.get(), e))
      if (chosen.contains(mjs_getString(mjs_getName(e)))) {
        auto g = mjs_asGeom(e);
        g->contype = g->conaffinity = 1;
      }
    compile();
    supplement = ids(chosen);
  }
  out->visual = ids(visual_names);
  out->supplement = supplement;
  for (int g = 0; g < out->model->ngeom; ++g)
    if (collision(g) &&
        !std::binary_search(supplement.begin(), supplement.end(), g))
      out->collision.push_back(g);
  return NativeHeadEvaluator(std::move(out));
}

namespace {
using Spec = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
using Tree = boost::property_tree::ptree;
using V = umr::Value;
V evaluator_json(const std::filesystem::path &p) {
  std::ifstream in(p);
  if (!in)
    throw std::invalid_argument("Evaluator config missing: " + p.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(in), {}));
}
const V &field(const V &v, const std::string &k) {
  auto p = v.find(k);
  if (!p)
    throw std::invalid_argument("Evaluator config missing field " + k);
  return *p;
}
std::string text(const V &v) {
  if (v.kind != V::Kind::String)
    throw std::invalid_argument("Evaluator expected string");
  return v.text;
}
Spec parse_spec(const std::filesystem::path &p) {
  char error[2048]{};
  Spec s(mj_parseXML(p.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!s)
    throw std::invalid_argument("Evaluator parse " + p.string() + ": " + error);
  return s;
}
std::string name(mjsElement *e) { return mjs_getString(mjs_getName(e)); }
std::vector<mjsElement *> elements(mjSpec *s, mjtObj kind) {
  std::vector<mjsElement *> out;
  for (auto e = mjs_firstElement(s, kind); e; e = mjs_nextElement(s, e))
    out.push_back(e);
  return out;
}
std::string mesh_relative(std::string s) {
  if (s.starts_with("package://")) {
    s = s.substr(10);
    auto slash = s.find('/');
    if (slash == std::string::npos)
      throw std::invalid_argument("Malformed mesh package URI");
    s = s.substr(slash + 1);
  }
  return s;
}
RawMesh evaluator_mesh(const std::filesystem::path &p) {
  auto ext = p.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  if (ext != ".stl")
    return load_raw_mesh(p);
  std::ifstream in(p, std::ios::binary);
  if (!in)
    throw std::invalid_argument("Missing evaluator mesh: " + p.string());
  std::string bytes(std::istreambuf_iterator<char>(in), {});
  uint32_t n = 0;
  if (bytes.size() >= 84)
    std::memcpy(&n, bytes.data() + 80, 4);
  RawMesh out;
  if (bytes.size() == 84 + size_t(n) * 50) {
    for (size_t i = 0; i < n; ++i) {
      Eigen::Vector3i f;
      for (int j = 0; j < 3; ++j) {
        Vec3 v;
        for (int k = 0; k < 3; ++k) {
          float x;
          std::memcpy(&x, bytes.data() + 84 + i * 50 + 12 + j * 12 + k * 4, 4);
          v[k] = x;
        }
        f[j] = out.vertices.size();
        out.vertices.push_back(v);
      }
      out.faces.push_back(f);
    }
  } else {
    std::istringstream stream(bytes);
    std::string w;
    int j = 0;
    Eigen::Vector3i f;
    while (stream >> w)
      if (w == "vertex") {
        Vec3 v;
        if (!(stream >> v[0] >> v[1] >> v[2]))
          throw std::invalid_argument("Malformed STL");
        f[j++] = out.vertices.size();
        out.vertices.push_back(v);
        if (j == 3) {
          out.faces.push_back(f);
          j = 0;
        }
      }
    if (j || out.faces.empty())
      throw std::invalid_argument("Incomplete STL");
  }
  return out;
}
double evaluator_sum(const double *p, size_t n) {
  if (n < 8) {
    double s = -0.;
    for (size_t i = 0; i < n; ++i)
      s += p[i];
    return s;
  }
  if (n <= 128) {
    double a[8];
    std::copy(p, p + 8, a);
    size_t i = 8;
    for (; i + 7 < n; i += 8)
      for (int k = 0; k < 8; ++k)
        a[k] += p[i + k];
    double s =
        ((a[0] + a[1]) + (a[2] + a[3])) + ((a[4] + a[5]) + (a[6] + a[7]));
    for (; i < n; ++i)
      s += p[i];
    return s;
  }
  size_t split = n / 2;
  split -= split % 8;
  return evaluator_sum(p, split) + evaluator_sum(p + split, n - split);
}
Points even_samples(const RawMesh &mesh, int count) {
  if (count <= 0 || count > INT_MAX / 3)
    throw std::invalid_argument("Evaluator slab sample count");
  std::vector<double> areas;
  for (auto f : mesh.faces) {
    auto cross = (mesh.vertices[f[1]] - mesh.vertices[f[0]])
                     .cross(mesh.vertices[f[2]] - mesh.vertices[f[1]]);
    areas.push_back(.5 * cross.norm());
  }
  double radius =
      std::sqrt(evaluator_sum(areas.data(), areas.size()) / (3 * count));
  if (!(radius > 0))
    throw std::invalid_argument("Evaluator zero area slab mesh");
  auto samples =
      hand_sample_surface(HandMesh{mesh.vertices, mesh.faces}, 3 * count, 0)
          .points;
  using Cell = std::array<int64_t, 3>;
  std::map<Cell, std::vector<size_t>> cells;
  std::vector<std::pair<size_t, size_t>> pairs;
  std::vector<size_t> degree(samples.size());
  for (size_t i = 0; i < samples.size(); ++i) {
    Cell key;
    for (int k = 0; k < 3; ++k)
      key[k] = std::floor(samples[i][k] / radius);
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y)
        for (int z = -1; z <= 1; ++z) {
          Cell near{key[0] + x, key[1] + y, key[2] + z};
          auto it = cells.find(near);
          if (it == cells.end())
            continue;
          for (size_t j : it->second) {
            auto d = (samples[i] - samples[j]).eval();
            if ((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] <= radius * radius) {
              pairs.emplace_back(j, i);
              ++degree[j];
              ++degree[i];
            }
          }
        }
    cells[key].push_back(i);
  }
  std::vector<bool> keep(samples.size(), true);
  for (auto [a, b] : pairs)
    keep[degree[a] >= degree[b] ? a : b] = false;
  Points out;
  for (size_t i = 0; i < samples.size() && out.size() < size_t(count); ++i)
    if (keep[i])
      out.push_back(samples[i]);
  return out;
}
RawMesh slab_hull(const Points &points) {
  std::vector<double> data;
  for (auto p : points)
    for (int k = 0; k < 3; ++k)
      data.push_back(p[k]);
  qhT state;
  qhT *qh = &state;
  qh_zero(qh, stderr);
  struct Release {
    qhT *q;
    ~Release() {
      qh_freeqhull(q, !qh_ALL);
      int a, b;
      qh_memfreeshort(q, &a, &b);
    }
  } release{qh};
  char flags[] = "qhull Qt QbB Pp";
  int code = qh_new_qhull(qh, 3, points.size(), data.data(), False, flags,
                          nullptr, stderr);
  if (code) {
    qh_freeqhull(qh, !qh_ALL);
    int a, b;
    qh_memfreeshort(qh, &a, &b);
    qh_zero(qh, stderr);
    data.clear();
    for (auto p : points)
      for (int k = 0; k < 3; ++k)
        data.push_back(p[k]);
    char retry[] = "qhull Qt QJ";
    code = qh_new_qhull(qh, 3, points.size(), data.data(), False, retry,
                        nullptr, stderr);
  }
  if (code)
    throw std::invalid_argument(
        "Evaluator slab Qhull failed after original QJ fallback");
  RawMesh out;
  std::vector<int> indices;
  vertexT *vertex;
  FORALLvertices indices.push_back(qh_pointid(qh, vertex->point));
  std::sort(indices.begin(), indices.end());
  std::map<std::array<int64_t, 3>, int> unique;
  std::map<int, int> index;
  for (int i : indices) {
    std::array<int64_t, 3> key;
    for (int k = 0; k < 3; ++k)
      key[k] = std::nearbyint(points[i][k] * 1e8);
    auto [it, inserted] = unique.emplace(key, out.vertices.size());
    if (inserted)
      out.vertices.push_back(points[i]);
    index[i] = it->second;
  }
  facetT *facet;
  vertexT **vertexp;
  Vec3 center = Vec3::Zero();
  for (auto p : out.vertices)
    center += p;
  center /= out.vertices.size();
  FORALLfacets {
    std::array<int, 3> ids;
    int n = 0;
    FOREACHvertex_(facet->vertices) {
      if (n >= 3)
        throw std::invalid_argument("Nontriangular slab hull");
      ids[n++] = qh_pointid(qh, vertex->point);
    }
    if (n != 3)
      throw std::invalid_argument("Incomplete slab hull");
    // SciPy ConvexHull preserves facet vertex order (only Delaunay swaps).
    Eigen::Vector3i f(index.at(ids[0]), index.at(ids[1]), index.at(ids[2]));
    const auto &a = out.vertices[f[0]], &b = out.vertices[f[1]],
               &c = out.vertices[f[2]];
    auto normal = (b - a).cross(c - b).eval();
    if (normal.norm() <= 1e-13)
      continue;
    if (normal.dot((a + b + c) / 3. - center) < 0)
      std::swap(f[0], f[2]);
    out.faces.push_back(f);
  }
  return out;
}
void set_mesh(mjsMesh *me, const RawMesh &mesh) {
  std::vector<float> v;
  std::vector<int> f;
  for (auto p : mesh.vertices)
    for (int k = 0; k < 3; ++k)
      v.push_back(float(p[k]));
  for (auto face : mesh.faces)
    for (int k = 0; k < 3; ++k)
      f.push_back(face[k]);
  mjs_setFloat(me->uservert, v.data(), v.size());
  mjs_setInt(me->userface, f.data(), f.size());
}
std::map<std::string, RawMesh> convex_slabs(mjSpec *spec, const V &slabs) {
  std::map<std::string, RawMesh> generated;
  auto number = [](const V &v) {
    return v.kind == V::Kind::Integer ? std::stod(v.text) : v.real;
  };
  for (auto &[link, opt] : slabs.entries) {
    auto body = mjs_findBody(spec, link.c_str());
    if (!body)
      throw std::invalid_argument("Evaluator slab body missing: " + link);
    std::vector<mjsGeom *> geoms;
    for (auto e = mjs_firstChild(body, mjOBJ_GEOM, 0); e;
         e = mjs_nextChild(body, e, 0)) {
      auto g = mjs_asGeom(e);
      if ((g->contype || g->conaffinity) &&
          std::strlen(mjs_getString(g->meshname)))
        geoms.push_back(g);
    }
    if (geoms.empty())
      throw std::invalid_argument("Evaluator slab collision mesh absent");
    std::string axis = opt.find("axis") ? text(*opt.find("axis")) : "y";
    int ax = axis == "x" ? 0 : axis == "y" ? 1 : axis == "z" ? 2 : -1;
    double slab = opt.find("slab_m") ? number(*opt.find("slab_m")) : .005,
           pad = opt.find("pad_m") ? number(*opt.find("pad_m")) : .001;
    double sample_count =
        opt.find("samples") ? number(*opt.find("samples")) : 40000;
    if (ax < 0 || !std::isfinite(slab) || slab <= 0 || !std::isfinite(pad) ||
        pad < 0 || !std::isfinite(sample_count) || sample_count < 1 ||
        sample_count > INT_MAX / 3 || std::floor(sample_count) != sample_count)
      throw std::invalid_argument("Invalid evaluator slab parameters");
    for (auto g : geoms) {
      mjsMesh *source = nullptr;
      for (auto e : elements(spec, mjOBJ_MESH))
        if (name(e) == mjs_getString(g->meshname))
          source = mjs_asMesh(e);
      if (!source)
        throw std::invalid_argument("Evaluator slab source missing");
      auto mesh = evaluator_mesh(mjs_getString(source->file));
      for (auto &p : mesh.vertices)
        for (int k = 0; k < 3; ++k)
          p[k] *= source->scale[k];
      auto samples = even_samples(mesh, int(sample_count));
      Points points = mesh.vertices;
      points.insert(points.end(), samples.begin(), samples.end());
      double lo = points.front()[ax], hi = lo;
      for (auto p : points) {
        lo = std::min(lo, p[ax]);
        hi = std::max(hi, p[ax]);
      }
      size_t n = std::ceil((hi - lo) / slab);
      if (n > 1000000)
        throw std::invalid_argument("Too many evaluator slabs");
      double step = (lo + slab) - lo;
      bool first = true;
      for (size_t k = 0; k < n; ++k) {
        double a = lo + double(k) * step;
        Points selected;
        for (auto p : points)
          if (p[ax] >= a - pad && p[ax] <= a + slab + pad)
            selected.push_back(p);
        if (selected.size() < 4)
          continue;
        auto hull = slab_hull(selected);
        std::ostringstream label;
        label << name(source->element) << "_slab" << std::setw(2)
              << std::setfill('0') << k;
        auto meshname = label.str();
        auto me = mjs_addMesh(spec, nullptr);
        mjs_setName(me->element, meshname.c_str());
        set_mesh(me, hull);
        generated[meshname] = hull;
        if (first) {
          mjs_setString(g->meshname, meshname.c_str());
          first = false;
        } else {
          auto other = mjs_addGeom(body, nullptr);
          other->type = mjGEOM_MESH;
          mjs_setString(other->meshname, meshname.c_str());
          std::copy(g->pos, g->pos + 3, other->pos);
          std::copy(g->quat, g->quat + 4, other->quat);
          other->contype = g->contype;
          other->conaffinity = g->conaffinity;
          other->group = g->group;
          std::copy(g->rgba, g->rgba + 4, other->rgba);
        }
      }
    }
  }
  return generated;
}
Mat3 quat_matrix(const double *q) {
  // scipy Rotation.from_quat normalizes, then evaluates this exact expression.
  double n =
      std::sqrt(((q[1] * q[1] + q[2] * q[2]) + q[3] * q[3]) + q[0] * q[0]);
  if (!(n > 0) || !std::isfinite(n))
    throw std::invalid_argument("Invalid evaluator quaternion");
  double w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
  double xx = x * x, yy = y * y, zz = z * z, ww = w * w, xy = x * y, zw = z * w,
         xz = x * z, yw = y * w, yz = y * z, xw = x * w;
  Mat3 r;
  r << xx - yy - zz + ww, 2 * (xy - zw), 2 * (xz + yw), 2 * (xy + zw),
      -xx + yy - zz + ww, 2 * (yz - xw), 2 * (xz - yw), 2 * (yz + xw),
      -xx - yy + zz + ww;
  return r;
}
Mat3 evaluator_product(const Mat3 &a, const Mat3 &b) {
  Mat3 out;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double s = 0;
      for (int k = 0; k < 3; ++k)
        s = std::fma(a(i, k), b(k, j), s);
      out(i, j) = s;
    }
  return out;
}
void reflect_position(double *p, const Mat3 &M) {
  Vec3 out;
  for (int i = 0; i < 3; ++i) {
    double s = 0;
    for (int k = 0; k < 3; ++k)
      s = std::fma(M(i, k), p[k], s);
    out[i] = s;
  }
  std::copy(out.data(), out.data() + 3, p);
}
void reflect_quat(double *q, const Mat3 &M) {
  auto r = evaluator_product(evaluator_product(M, quat_matrix(q)), M);
  auto v = scipy_orthogonal_quaternion(r);
  std::copy(v.data(), v.data() + 4, q);
}
} // namespace

NativeHeadEvaluator compose_head_evaluator(const std::filesystem::path &configs,
                                           const std::filesystem::path &assets,
                                           const CombinedHoiRobot &robot) {
  auto body = evaluator_json(configs / "robots" / (robot.body_name + ".json"));
  auto hand = evaluator_json(configs / "robots" / (robot.hand_name + ".json"));
  const auto ev = field(robot.humanoid, "evaluation");
  auto raw = evaluator_json(text(field(ev, "hoi_config")));
  const V *model = nullptr;
  if (auto e = body.find("evaluation"))
    model = e->find("model");
  auto usable = [](const V *v) {
    return v && v->kind == V::Kind::String && !v->text.empty();
  };
  if (!usable(model))
    model = body.find("mjcf");
  if (!usable(model))
    model = body.find("urdf");
  if (!usable(model))
    throw std::invalid_argument("Body evaluator model absent");
  auto path = assets / text(*model);
  auto spec = parse_spec(path);
  mjs_setDeepCopy(spec.get(), 1);
  if (path.extension() == ".urdf") {
    mjs_setString(spec->compiler.meshdir, "");
    spec->compiler.discardvisual = 0;
    spec->compiler.fusestatic = 0;
    auto root =
        mjs_findBody(spec.get(), text(field(body, "root_link")).c_str());
    if (!root)
      throw std::invalid_argument("Body evaluator root missing");
    bool free = false;
    for (auto e = mjs_firstChild(root, mjOBJ_JOINT, 0); e;
         e = mjs_nextChild(root, e, 0))
      free |= mjs_asJoint(e)->type == mjJNT_FREE;
    if (!free)
      mjs_addFreeJoint(root);
  }
  std::set<std::string> removed;
  if (auto p = raw.find("remove_body_meshes"))
    for (auto &v : p->items)
      removed.insert(text(v));
  for (auto e : elements(spec.get(), mjOBJ_GEOM))
    if (removed.contains(std::string(mjs_getString(mjs_asGeom(e)->meshname))))
      mjs_delete(spec.get(), e);
  for (auto e : elements(spec.get(), mjOBJ_MESH))
    if (removed.contains(name(e)))
      mjs_delete(spec.get(), e);
  for (auto &n : removed)
    if (auto b = mjs_findBody(spec.get(), n.c_str()))
      if (!mjs_firstChild(b, mjOBJ_BODY, 0) &&
          !mjs_firstChild(b, mjOBJ_GEOM, 0))
        mjs_delete(spec.get(), b->element);
  std::vector<std::pair<std::regex, std::string>> rules;
  if (auto mirror = raw.find("mirror"))
    if (auto rename = mirror->find("rename"))
      for (auto &r : rename->items) {
        if (r.items.size() != 2)
          throw std::invalid_argument("Evaluator rename pair");
        rules.emplace_back(std::regex(text(r.items[0])), text(r.items[1]));
      }
  if (rules.empty())
    rules.emplace_back(std::regex("^right_"), "left_");
  auto left = [&](std::string s) {
    auto original = s;
    for (auto &[re, replacement] : rules)
      s = std::regex_replace(s, re, replacement);
    if (s == original)
      throw std::invalid_argument("Evaluator unchanged left name: " + s);
    return s;
  };
  auto urdf = assets / text(field(hand, "urdf"));
  Tree doc;
  read_xml(urdf.string(), doc);
  std::vector<std::string> rels;
  std::map<std::string, std::vector<std::string>> collision_files;
  for (auto &[tag, node] : doc.get_child("robot"))
    if (tag == "link") {
      auto &files = collision_files[node.get<std::string>("<xmlattr>.name")];
      for (auto &[kind, g] : node)
        if (kind == "visual" || kind == "collision") {
          auto mesh = g.get_child_optional("geometry.mesh");
          std::string rel;
          if (mesh) {
            rel = mesh_relative(mesh->get<std::string>("<xmlattr>.filename"));
            rels.push_back(rel);
          }
          if (kind == "collision")
            files.push_back(rel);
        }
    }
  for (int side = 0; side < 2; ++side) {
    auto hs = parse_spec(urdf);
    std::map<std::string, mjsMesh *> meshes;
    for (auto e : elements(hs.get(), mjOBJ_MESH)) {
      auto me = mjs_asMesh(e);
      auto base = std::filesystem::path(std::string(mjs_getString(me->file)))
                      .filename();
      auto file = urdf.parent_path() / "meshes" / base;
      if (!std::filesystem::is_regular_file(file)) {
        auto it = std::find_if(rels.begin(), rels.end(), [&](auto &r) {
          return std::filesystem::path(r).filename() == base;
        });
        if (it == rels.end())
          throw std::invalid_argument("Cannot resolve hand mesh " +
                                      base.string());
        file = urdf.parent_path() / *it;
      }
      mjs_setString(me->file, file.c_str());
      meshes[name(e)] = me;
    }
    for (auto e : elements(hs.get(), mjOBJ_BODY)) {
      auto it = collision_files.find(name(e));
      if (it == collision_files.end() || it->second.empty())
        continue;
      auto b = mjs_asBody(e);
      std::vector<mjsGeom *> geoms;
      for (auto g = mjs_firstChild(b, mjOBJ_GEOM, 0); g;
           g = mjs_nextChild(b, g, 0))
        if (mjs_asGeom(g)->contype || mjs_asGeom(g)->conaffinity)
          geoms.push_back(mjs_asGeom(g));
      if (geoms.size() != it->second.size())
        throw std::invalid_argument("URDF collision geom count mismatch: " +
                                    name(e));
      for (size_t i = 0; i < geoms.size(); ++i) {
        auto g = geoms[i];
        auto &rel = it->second[i];
        if (rel.empty() || std::string(mjs_getString(g->meshname)).empty())
          continue;
        auto file = urdf.parent_path() / rel;
        auto source = meshes.at(std::string(mjs_getString(g->meshname)));
        if (std::string(mjs_getString(source->file)) == file.string())
          continue;
        auto n = std::filesystem::path(rel).stem().string() + "_collision";
        if (!meshes.contains(n)) {
          auto me = mjs_addMesh(hs.get(), nullptr);
          mjs_setName(me->element, n.c_str());
          mjs_setString(me->file, file.c_str());
          std::copy(source->scale, source->scale + 3, me->scale);
          meshes[n] = me;
        }
        mjs_setString(g->meshname, n.c_str());
      }
    }
    std::map<std::string, RawMesh> generated;
    if (auto hc = raw.find("hand_collision"))
      if (auto slabs = hc->find("convex_slabs"))
        generated = convex_slabs(hs.get(), *slabs);
    if (side) {
      std::map<std::string, std::string> mesh_names;
      for (auto e : elements(hs.get(), mjOBJ_MESH)) {
        auto me = mjs_asMesh(e);
        auto mesh = std::strlen(mjs_getString(me->file))
                        ? evaluator_mesh(mjs_getString(me->file))
                        : generated.at(name(e));
        std::vector<float> vertices;
        std::vector<int> faces;
        for (auto p : mesh.vertices) {
          for (int k = 0; k < 3; ++k)
            p[k] *= me->scale[k];
          for (int j = 0; j < 3; ++j) {
            double s = 0;
            for (int k = 0; k < 3; ++k)
              s = std::fma(p[k], robot.hand_mirror(k, j), s);
            vertices.push_back(float(s));
          }
        }
        for (auto f : mesh.faces)
          for (int k = 2; k >= 0; --k)
            faces.push_back(f[k]);
        auto old = name(e),
             n = old.starts_with("right_") ? left(old) : "left_" + old;
        mesh_names[old] = n;
        mjs_setName(e, n.c_str());
        mjs_setString(me->file, "");
        std::fill(me->scale, me->scale + 3, 1.);
        mjs_setFloat(me->uservert, vertices.data(), vertices.size());
        mjs_setInt(me->userface, faces.data(), faces.size());
      }
      for (auto e : elements(hs.get(), mjOBJ_GEOM)) {
        auto g = mjs_asGeom(e);
        if (!std::string(mjs_getString(g->meshname)).empty())
          mjs_setString(
              g->meshname,
              mesh_names.at(std::string(mjs_getString(g->meshname))).c_str());
        reflect_position(g->pos, robot.hand_mirror);
        reflect_quat(g->quat, robot.hand_mirror);
        auto n = name(e);
        if (!n.empty()) {
          n = std::regex_search(n, rules.front().first) ? left(n) : "left_" + n;
          mjs_setName(e, n.c_str());
        }
      }
      for (auto e : elements(hs.get(), mjOBJ_BODY))
        if (name(e) != "world") {
          auto b = mjs_asBody(e);
          mjs_setName(e, left(name(e)).c_str());
          reflect_position(b->pos, robot.hand_mirror);
          reflect_quat(b->quat, robot.hand_mirror);
          reflect_position(b->ipos, robot.hand_mirror);
          reflect_quat(b->iquat, robot.hand_mirror);
          bool nonzero = false, allnan = true;
          for (double x : b->fullinertia) {
            nonzero |= x != 0;
            allnan &= std::isnan(x);
          }
          if (nonzero && !allnan) {
            auto f = b->fullinertia;
            Mat3 I;
            I << f[0], f[3], f[4], f[3], f[1], f[5], f[4], f[5], f[2];
            I = evaluator_product(evaluator_product(robot.hand_mirror, I),
                                  robot.hand_mirror);
            f[0] = I(0, 0);
            f[1] = I(1, 1);
            f[2] = I(2, 2);
            f[3] = I(0, 1);
            f[4] = I(0, 2);
            f[5] = I(1, 2);
          }
        }
      for (auto e : elements(hs.get(), mjOBJ_JOINT)) {
        auto j = mjs_asJoint(e);
        mjs_setName(e, left(name(e)).c_str());
        reflect_position(j->axis, -robot.hand_mirror);
        reflect_position(j->pos, robot.hand_mirror);
      }
    }
    auto parent = mjs_findBody(spec.get(), robot.mount_parents[side].c_str());
    if (!parent)
      throw std::invalid_argument("Evaluator hand mount parent missing");
    auto frame = mjs_addFrame(parent, nullptr);
    auto &T = robot.mounts[side];
    for (int k = 0; k < 3; ++k)
      frame->pos[k] = T(k, 3);
    auto q = scipy_orthogonal_quaternion(T.topLeftCorner<3, 3>());
    std::copy(q.data(), q.data() + 4, frame->quat);
    auto palm = text(field(hand, "palm_link"));
    if (side)
      palm = left(palm);
    auto root = mjs_findBody(hs.get(), palm.c_str());
    if (!root || !mjs_attach(frame->element, root->element, "", ""))
      throw std::invalid_argument("Evaluator hand attach failed: " +
                                  std::string(mjs_getError(spec.get())));
  }
  return NativeHeadEvaluator::from_spec(spec.get(), robot.humanoid);
}
} // namespace htmr::emr::hoi
