// Production geometry derivation from pinned EMR robot config and raw URDF
// meshes.
#include "production_geometry.hpp"
#include "geometry_backend.hpp"
#include "numpy_profile.hpp"
#include "umr/value.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cstring>
#include <fstream>
#include <libqhull_r/qhull_ra.h>
#include <map>
#include <numeric>
#include <set>
#include <sstream>
namespace htmr::emr {
namespace {
using V = Eigen::Vector3d;
using M = Eigen::Matrix4d;
using J = umr::Value;
const std::array<std::string, 5> fingers{"thumb", "index", "middle", "ring",
                                         "pinky"};
const std::array<std::string, 3> segments{"proximal", "middle", "distal"};
void need(bool b, const std::string &s) {
  if (!b)
    throw std::invalid_argument(s);
}
std::string contents(const std::filesystem::path &p) {
  std::ifstream f(p, std::ios::binary);
  need(bool(f), "cannot read " + p.string());
  return {std::istreambuf_iterator<char>(f), {}};
}
const J &at(const J &v, const std::string &k) {
  auto *p = v.find(k);
  need(p, "missing robot config field " + k);
  return *p;
}
std::string str(const J &v) {
  need(v.kind == J::Kind::String, "expected string");
  return v.text;
}
double num(const J &v) {
  return v.kind == J::Kind::Integer ? std::stod(v.text) : v.real;
}
std::vector<std::string> strings(const J &v) {
  need(v.kind == J::Kind::Array, "expected string array");
  std::vector<std::string> o;
  for (auto &x : v.items)
    o.push_back(str(x));
  return o;
}
bool contains(const std::vector<std::string> &v, const std::string &s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}
V unit(const V &v) {
  need(v.norm() > 0, "degenerate derived direction");
  return v / v.norm();
}
V ortho(const V &v, const V &a) {
  return unit(v - geometry_backend::dot3(v, a) * a);
}
V xyz(const std::string &s) {
  V v;
  std::istringstream f(s);
  need(bool(f >> v[0] >> v[1] >> v[2]), "invalid xyz");
  return v;
}
M transform(const boost::property_tree::ptree &n) {
  M t = M::Identity();
  V r = xyz(n.get<std::string>("origin.<xmlattr>.rpy", "0 0 0"));
  t.topLeftCorner<3, 3>() = (Eigen::AngleAxisd(r.z(), V::UnitZ()) *
                             Eigen::AngleAxisd(r.y(), V::UnitY()) *
                             Eigen::AngleAxisd(r.x(), V::UnitX()))
                                .toRotationMatrix();
  t.topRightCorner<3, 1>() =
      xyz(n.get<std::string>("origin.<xmlattr>.xyz", "0 0 0"));
  return t;
}
M inverse4(const M &a) { return geometry_backend::inverse4(a); }
void apply(HandMesh &m, const M &t) {
  if ((t - M::Identity()).cwiseAbs().maxCoeff() < 1e-8)
    return;
  Eigen::MatrixXd stack(4, m.vertices.size());
  for (size_t i = 0; i < m.vertices.size(); ++i) {
    stack.col(i).head<3>() = m.vertices[i];
    stack(3, i) = 1.;
  }
  auto result = hand_numpy::matmul(t, stack);
  for (size_t i = 0; i < m.vertices.size(); ++i)
    m.vertices[i] = result.col(i).head<3>();
}
void append(HandMesh &a, const HandMesh &b) {
  int n = a.vertices.size();
  a.vertices.insert(a.vertices.end(), b.vertices.begin(), b.vertices.end());
  for (auto f : b.faces)
    a.faces.push_back((f.array() + n).matrix());
}
HandMesh read_mesh(const std::filesystem::path &path) {
  auto data = contents(path);
  HandMesh m;
  auto ext = path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
  if (ext == ".stl") {
    uint32_t nf = 0;
    if (data.size() >= 84)
      std::memcpy(&nf, data.data() + 80, 4);
    if (data.size() == 84 + size_t(nf) * 50) {
      for (uint32_t i = 0; i < nf; ++i) {
        Eigen::Vector3i f;
        for (int j = 0; j < 3; ++j) {
          V p;
          for (int k = 0; k < 3; ++k) {
            float x;
            std::memcpy(&x, data.data() + 84 + i * 50 + 12 + j * 12 + k * 4, 4);
            p[k] = x;
          }
          f[j] = m.vertices.size();
          m.vertices.push_back(p);
        }
        m.faces.push_back(f);
      }
    } else {
      std::istringstream in(data);
      std::string word;
      Eigen::Vector3i f;
      int j = 0;
      while (in >> word)
        if (word == "vertex") {
          V p;
          need(bool(in >> p[0] >> p[1] >> p[2]), "bad ASCII STL");
          f[j++] = m.vertices.size();
          m.vertices.push_back(p);
          if (j == 3) {
            m.faces.push_back(f);
            j = 0;
          }
        }
      need(j == 0, "incomplete STL facet");
    }
  } else if (ext == ".obj") {
    std::istringstream in(data);
    std::string line;
    while (std::getline(in, line)) {
      std::istringstream f(line);
      std::string tag;
      f >> tag;
      if (tag == "v") {
        V p;
        need(bool(f >> p[0] >> p[1] >> p[2]), "bad OBJ vertex");
        m.vertices.push_back(p);
      } else if (tag == "f") {
        std::vector<int> idx;
        std::string s;
        while (f >> s) {
          int n = std::stoi(s.substr(0, s.find('/')));
          idx.push_back(n > 0 ? n - 1 : int(m.vertices.size()) + n);
        }
        need(idx.size() == 3, "production OBJ requires triangular faces");
        m.faces.push_back({idx[0], idx[1], idx[2]});
      }
    }
  } else
    throw std::invalid_argument("unsupported production mesh extension " + ext);
  need(!m.faces.empty(), "empty mesh " + path.string());
  // Trimesh process: merge vertices at 1e-8, retaining first-appearance order.
  std::map<std::array<int64_t, 3>, int> unique;
  HandPoints v;
  std::vector<int> map;
  for (auto &p : m.vertices) {
    std::array<int64_t, 3> key;
    for (int k = 0; k < 3; ++k)
      key[k] = int64_t(std::nearbyint(p[k] * 1e8));
    auto [it, added] = unique.emplace(key, v.size());
    if (added)
      v.push_back(p);
    map.push_back(it->second);
  }
  for (auto &f : m.faces)
    for (int k = 0; k < 3; ++k)
      f[k] = map.at(f[k]);
  m.vertices = std::move(v);
  return m;
}
std::vector<int> farthest(const std::vector<DexterousHandPlane> &p, int n) {
  need(!p.empty(), "empty hull");
  n = std::min(n, int(p.size()));
  std::vector<int> idx{0};
  std::vector<double> d(p.size(), INFINITY);
  while (int(idx.size()) < n) {
    for (int i = 0; i < int(p.size()); ++i)
      d[i] = std::min(d[i], (p[i].normal - p[idx.back()].normal).norm());
    idx.push_back(std::max_element(d.begin(), d.end()) - d.begin());
  }
  return idx;
}
std::vector<DexterousHandPlane> hull(const HandPoints &p) {
  std::vector<double> x;
  for (auto &v : p)
    for (int k = 0; k < 3; ++k)
      x.push_back(v[k]);
  qhT context;
  qhT *qh = &context;
  qh_zero(qh, stderr);
  char options[] = "qhull Qt";
  int status =
      qh_new_qhull(qh, 3, p.size(), x.data(), False, options, nullptr, stderr);
  std::vector<DexterousHandPlane> out;
  if (!status) {
    facetT *facet;
    FORALLfacets {
      out.push_back({V(facet->normal[0], facet->normal[1], facet->normal[2]),
                     facet->offset});
    }
  }
  qh_freeqhull(qh, !qh_ALL);
  int a, b;
  qh_memfreeshort(qh, &a, &b);
  need(status == 0 && !out.empty(), "palm Qhull failed");
  return out;
}
} // namespace
HandMesh load_hand_mesh(const std::filesystem::path &path) { return read_mesh(path); }
HandRobotSpec load_hand_robot_spec(const std::filesystem::path &json,
                                   const std::filesystem::path &assets) {
  auto j = umr::parse_json(contents(json));
  HandRobotSpec s;
  s.name = str(at(j, "name"));
  s.side = str(at(j, "side"));
  s.urdf = assets / str(at(j, "urdf"));
  s.palm_link = str(at(j, "palm_link"));
  s.flexion_sign = num(at(j, "flexion_sign"));
  for (int i = 0; i < 5; ++i) {
    auto &f = at(at(j, "fingers"), fingers[i]);
    auto &out = s.fingers[i];
    for (int k = 0; k < 3; ++k)
      out.segments[k] = str(at(at(f, "segment_links"), segments[k]));
    auto flex = strings(at(f, "flexion_joints"));
    need(flex.size() == 3, "three flexion joints required");
    std::copy(flex.begin(), flex.end(), out.flexion.begin());
    out.joints = strings(at(f, "joints"));
    out.abduction = strings(at(f, "abduction_joints"));
    out.tip = str(at(f, "tip_frame"));
  }
  for (auto &[k, v] : at(j, "semantic_map").entries)
    s.semantic.emplace_back(k, v.kind == J::Kind::Null ? "" : str(v));
  for (auto &[k, v] : at(j, "pad_geometry").entries)
    s.components.emplace_back(k, strings(v));
  s.palm_group = strings(at(j, "palm_group_links"));
  s.capsule_segments = strings(at(j, "capsule_segments"));
  s.palm_test_segments = strings(at(j, "palm_test_segments"));
  if (auto *v = j.find("palm_test_exclude"))
    s.palm_test_exclude = strings(*v);
  if (auto *v = j.find("palm_hull_max_planes"); v && v->kind != J::Kind::Null)
    s.palm_hull_max_planes = num(*v);
  std::array<std::string, 4> names{"hand_centre", "index_knuckle",
                                   "middle_knuckle", "pinky_knuckle"};
  for (int i = 0; i < 4; ++i)
    s.palm_keypoints[i] = str(at(at(j, "palm_keypoint_links"), names[i]));
  if (auto *g = j.find("geometry")) {
    auto &p = s.parameters;
#define READ_REAL(k)                                                           \
  if (auto *v = g->find(#k))                                                   \
  p.k = num(*v)
    READ_REAL(pad_spacing);
    READ_REAL(surface_spacing);
    READ_REAL(palmar_cos);
    READ_REAL(apex_distal_fraction);
    READ_REAL(apex_plateau_tol);
    READ_REAL(belly_radius);
    READ_REAL(centerline_band);
    READ_REAL(capsule_radius_percentile);
    READ_REAL(max_pad_samples);
    READ_REAL(centerline_nodes);
    READ_REAL(seed);
#undef READ_REAL
  }
  return s;
}
HandProductionGeometry derive_hand_production_geometry(const HandRobotSpec &s) {
  HandProductionGeometry out;
  out.spec = s;
  out.region_pad.fill(-1);
  auto &g = out.solver;
  const auto &p = s.parameters;
  need(std::isfinite(p.capsule_radius_percentile) &&
           p.capsule_radius_percentile >= 0 &&
           p.capsule_radius_percentile <= 100,
       "capsule radius percentile must be in [0,100]");
  need(std::isfinite(p.pad_spacing) && p.pad_spacing > 0 &&
           std::isfinite(p.surface_spacing) && p.surface_spacing > 0 &&
           p.max_pad_samples > 0 && p.centerline_nodes >= 2 && p.seed >= 0,
       "invalid sampling spacing, cap, centerline count or seed");
  boost::property_tree::ptree doc;
  read_xml(s.urdf.string(), doc);
  std::map<std::string, boost::property_tree::ptree> link_nodes;
  std::vector<std::string> xml_links;
  for (auto &[tag, n] : doc.get_child("robot")) {
    if (tag == "link") {
      auto name = n.get<std::string>("<xmlattr>.name");
      xml_links.push_back(name);
      link_nodes[name] = n;
    }
    if (tag == "joint" && n.get<std::string>("<xmlattr>.type") != "fixed" &&
        !n.get_child_optional("mimic"))
      g.joint_names.push_back(n.get<std::string>("<xmlattr>.name"));
  }
  auto robot = RobotKinematics::from_urdf(s.urdf.string(), g.joint_names);
  // Original KinematicTree link order is root then joints in topological order.
  std::vector<std::string> frontier{robot.root_link()};
  g.link_names = frontier;
  while (!frontier.empty()) {
    std::vector<std::string> next;
    for (auto &parent : frontier)
      for (auto &[tag, n] : doc.get_child("robot"))
        if (tag == "joint" &&
            n.get<std::string>("parent.<xmlattr>.link") == parent)
          next.push_back(n.get<std::string>("child.<xmlattr>.link"));
    g.link_names.insert(g.link_names.end(), next.begin(), next.end());
    frontier = std::move(next);
  }
  // Geometry is prepared at zero joint angles. Original Torch FK performs
  // non-fused local and world products; shared locomotion FK uses another
  // arithmetic context. Keep this rest-only map local to geometry preparation.
  auto torch_product = [](const M &a, const M &b) {
    M c;
    for (int i = 0; i < 4; ++i)
      for (int j = 0; j < 4; ++j) {
        double v = 0.;
        for (int k = 0; k < 4; ++k)
          v += a(i, k) * b(k, j);
        c(i, j) = v;
      }
    return c;
  };
  std::unordered_map<std::string, M> rest_links;
  rest_links.emplace(robot.root_link(), M::Identity());
  // RobotKinematics exposes joints in parent-before-child order.
  for (const auto &j : robot.joints())
    rest_links.emplace(j.child,
                       torch_product(rest_links.at(j.parent),
                                     torch_product(j.origin, M::Identity())));
  std::map<std::string, int> li;
  for (int i = 0; i < int(g.link_names.size()); ++i)
    li[g.link_names[i]] = i;
  auto pose = [&](const std::string &l) -> const M & {
    return rest_links.at(l);
  };
  auto origin = [&](const std::string &l) -> V {
    return pose(l).topRightCorner<3, 1>();
  };
  auto local = [&](const std::string &l, const V &v, bool point = false) -> V {
    Eigen::Matrix<double, 4, 4, Eigen::RowMajor> matrix = pose(l);
    V input = point ? V(v - origin(l)) : v;
    return geometry_backend::rotate(matrix, input, true);
  };
  auto velocity = [&](const std::string &joint, const V &point) -> V {
    for (auto &j : robot.joints())
      if (j.name == joint) {
        M t = hand_numpy::matmul(pose(j.parent), j.origin);
        Eigen::Matrix<double, 4, 4, Eigen::RowMajor> matrix = t;
        V axis;
        axis = geometry_backend::rotate(matrix, j.axis, false);
        return axis.cross(point - t.topRightCorner<3, 1>());
      }
    throw std::invalid_argument("unknown flexion joint");
  };
  V axis_world =
      unit(origin(s.palm_keypoints[2]) - origin(s.palm_keypoints[0]));
  V thumbward = ortho(origin(s.palm_keypoints[1]) - origin(s.palm_keypoints[3]),
                      axis_world);
  V palm = V::Zero();
  for (int f = 1; f < 5; ++f)
    palm += unit(s.flexion_sign *
                 velocity(s.fingers[f].flexion[0], origin(s.fingers[f].tip)));
  palm = ortho(palm / 4., axis_world);
  // RobotHand.rest_palm_frame uses Torch reduction arithmetic, independent
  // of the NumPy directions used to derive collision geometry.
  V torch_forward = origin(s.palm_keypoints[2]) - origin(s.palm_keypoints[0]);
  double torch_forward_norm =
      std::sqrt(std::fma(torch_forward[2], torch_forward[2],
                         std::fma(torch_forward[1], torch_forward[1],
                                  torch_forward[0] * torch_forward[0])));
  for (int c = 0; c < 3; ++c)
    torch_forward[c] = torch_forward[c] / torch_forward_norm;
  V torch_across = origin(s.palm_keypoints[3]) - origin(s.palm_keypoints[1]);
  double projection = torch_across[0] * torch_forward[0] +
                      torch_across[1] * torch_forward[1] +
                      torch_across[2] * torch_forward[2];
  torch_across -= projection * torch_forward;
  double torch_across_norm =
      std::sqrt(std::fma(torch_across[2], torch_across[2],
                         std::fma(torch_across[1], torch_across[1],
                                  torch_across[0] * torch_across[0])));
  for (int c = 0; c < 3; ++c)
    torch_across[c] = torch_across[c] / torch_across_norm;
  out.rest_palm.col(0) = torch_forward;
  out.rest_palm.col(1) = torch_across;
  out.rest_palm.col(2) = torch_forward.cross(torch_across);
  for (int f = 1; f < 5; ++f) {
    need(s.fingers[f].abduction.size() == 1,
         "one abduction joint per long finger required");
    V v = velocity(s.fingers[f].abduction[0], origin(s.fingers[f].tip));
    double a = v.dot(thumbward);
    need(std::abs(a) >= .5 * v.norm(), "abduction axis does not span palm");
    out.abduction_sign[f] = a > 0 ? 1 : -1;
  }
  std::map<std::pair<std::string, bool>, HandMesh> mesh_cache;
  auto mesh = [&](const std::string &l, bool fallback) -> HandMesh {
    auto key = std::pair{l, fallback};
    if (mesh_cache.contains(key))
      return mesh_cache.at(key);
    HandMesh m;
    auto &node = link_nodes.at(l);
    bool collision = false;
    for (auto &[tag, n] : node)
      collision |= tag == "collision";
    std::string wanted = (!collision && fallback) ? "visual" : "collision";
    for (auto &[tag, n] : node)
      if (tag == wanted) {
        auto geom = n.get_child("geometry");
        auto mn = geom.get_child_optional("mesh");
        need(bool(mn), "production mesh loader requires URDF mesh geometry");
        std::string name = mn->get<std::string>("<xmlattr>.filename");
        if (name.starts_with("package://")) {
          name = name.substr(10);
          auto slash = name.find('/');
          need(slash != std::string::npos, "bad package mesh URI");
          name = name.substr(slash + 1);
        }
        auto part = read_mesh(s.urdf.parent_path() / name);
        V scale = xyz(mn->get<std::string>("<xmlattr>.scale", "1 1 1"));
        for (auto &v : part.vertices)
          v = v.cwiseProduct(scale);
        apply(part, transform(n));
        append(m, part);
      }
    double volume = 0;
    for (auto &f : m.faces)
      volume +=
          m.vertices[f[0]].dot(m.vertices[f[1]].cross(m.vertices[f[2]])) / 6;
    if (volume < 0)
      for (auto &f : m.faces)
        std::swap(f[0], f[2]);
    mesh_cache[key] = m;
    return m;
  };
  auto components = [&](const std::string &l) {
    for (auto &[owner, v] : s.components)
      if (owner == l)
        return v;
    return std::vector<std::string>{l};
  };
  auto pad_meshes = [&](const std::string &l, bool fallback) {
    std::vector<HandMesh> v;
    std::vector<std::string> names;
    for (auto &comp : components(l)) {
      auto m = mesh(comp, fallback);
      if (m.faces.empty())
        continue;
      if (comp != l) {
        std::string cursor = comp;
        while (cursor != l) {
          auto it = std::find_if(robot.joints().begin(), robot.joints().end(),
                                 [&](auto &j) { return j.child == cursor; });
          need(it != robot.joints().end() && it->type == RobotJoint::Fixed,
               "pad component must have a fixed path to owner");
          cursor = it->parent;
        }
        apply(m, hand_numpy::matmul(inverse4(pose(l)), pose(comp)));
      }
      v.push_back(std::move(m));
      names.push_back(comp);
    }
    need(!v.empty(), "pad has no mesh " + l);
    return std::pair{v, names};
  };
  std::vector<std::string> pad_links;
  for (auto &[region, l] : s.semantic)
    if (!l.empty() && !contains(pad_links, l))
      pad_links.push_back(l);
  std::vector<HandSamples> samples;
  std::vector<std::vector<bool>> cones;
  std::map<std::string, int> padidx;
  for (auto &l : pad_links) {
    int fi = -1, seg = -1;
    for (int f = 0; f < 5; ++f)
      for (int k = 0; k < 3; ++k)
        if (s.fingers[f].segments[k] == l) {
          fi = f;
          seg = k;
        }
    auto [meshes, names] = pad_meshes(l, false);
    auto pts =
        hand_sample_union(meshes, p.pad_spacing, p.max_pad_samples, p.seed);
    DexterousHandPad pad;
    pad.link = li.at(l);
    V end;
    if (contains(s.palm_group, l)) {
      pad.palmar = local(l, palm);
      pad.axis = ortho(local(l, axis_world), pad.palmar);
    } else {
      need(fi >= 0, "semantic link has no segment");
      end =
          origin(seg < 2 ? s.fingers[fi].segments[seg + 1] : s.fingers[fi].tip);
      pad.axis = unit(local(l, end - origin(l)));
      pad.palmar =
          ortho(local(l, unit(s.flexion_sign *
                              velocity(s.fingers[fi].flexion[seg], end))),
                pad.axis);
    }
    std::vector<bool> cone, tactile, palmar_mask;
    for (int i = 0; i < int(pts.normals.size()); ++i) {
      cone.push_back(pts.normals[i].dot(pad.palmar) > p.palmar_cos);
      tactile.push_back(names.at(pts.component[i]) != l);
      palmar_mask.push_back(cone.back() || tactile.back());
    }
    out.palmar_masks.push_back(palmar_mask);
    out.tactile_masks.push_back(tactile);
    V start = V::Zero(), finish;
    if (fi >= 0)
      finish = local(
          l,
          origin(seg < 2 ? s.fingers[fi].segments[seg + 1] : s.fingers[fi].tip),
          true);
    else {
      V c = V::Zero();
      int n = 0;
      for (int i = 0; i < int(pts.points.size()); ++i)
        if (cone[i]) {
          c += pts.points[i];
          ++n;
        }
      need(n > 0, "empty palm cone");
      c /= n;
      c -= geometry_backend::dot3(c, pad.palmar) * pad.palmar;
      double a = INFINITY, b = -INFINITY;
      for (int i = 0; i < int(pts.points.size()); ++i)
        if (cone[i]) {
          V delta = pts.points[i] - c;
          double t = geometry_backend::dot3(delta, pad.axis);
          a = std::min(a, t);
          b = std::max(b, t);
        }
      start = c + a * pad.axis;
      finish = c + b * pad.axis;
    }
    out.centerlines.push_back(
        hand_fit_centerline(pts, pad.axis, pad.palmar, start, finish,
                            p.centerline_band, p.centerline_nodes));
    auto shapes = hand_shape_operators(pts);
    for (int i = 0; i < int(pts.points.size()); ++i)
      pad.samples.push_back(
          {pts.points[i], pts.normals[i], shapes[i], true, true});
    padidx[l] = g.pads.size();
    g.pads.push_back(std::move(pad));
    samples.push_back(std::move(pts));
    cones.push_back(std::move(cone));
  }
  size_t width = 0;
  for (auto &pad : g.pads)
    width = std::max(width, pad.samples.size());
  for (auto &pad : g.pads)
    pad.samples.resize(
        width, {V::Zero(), V::Zero(), Eigen::Matrix3d::Zero(), false, false});
  for (auto &mask : out.palmar_masks)
    mask.resize(width, false);
  for (auto &mask : out.tactile_masks)
    mask.resize(width, false);
  for (int r = 0; r < 18; ++r) {
    std::string name = r < 15 ? fingers[r / 3] + "_" + segments[r % 3]
                              : std::array<std::string, 3>{
                                    "palm", "upper_palm", "pinky_base"}[r - 15];
    for (auto &[region, l] : s.semantic)
      if (region == name && !l.empty())
        out.region_pad[r] = padidx.at(l);
  }
  for (int f = 0; f < 5; ++f) {
    int i = padidx.at(s.fingers[f].segments[2]);
    auto [a, b] = hand_pad_apex(samples[i], cones[i], g.pads[i].axis,
                                g.pads[i].palmar, p);
    g.tips.push_back({g.pads[i].link, a, b});
  }
  std::vector<int> cap_fingers, cap_segment;
  for (int f = 0; f < 5; ++f)
    for (auto &sn : s.capsule_segments) {
      int seg =
          std::find(segments.begin(), segments.end(), sn) - segments.begin();
      need(seg < 3, "unknown capsule segment");
      int idx = padidx.at(s.fingers[f].segments[seg]);
      auto &pts = samples[idx].points;
      need(pts.size() > 1, "capsule covariance requires at least two samples");
      V c = V::Zero();
      for (auto &v : pts)
        c += v;
      c /= pts.size();
      // np.cov recenters its input even after the explicit sample mean.
      V centered_mean = V::Zero();
      for (auto &v : pts)
        centered_mean += v - c;
      centered_mean /= pts.size();
      Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> centered(
          pts.size(), 3);
      for (size_t i = 0; i < pts.size(); ++i)
        centered.row(i) = (pts[i] - c) - centered_mean;
      Eigen::Matrix3d cov = geometry_backend::centered_gram(centered);
      cov *= 1. / (pts.size() - 1);
      V u = geometry_backend::principal_axis(cov);
      if (u.dot(g.pads[idx].axis) < 0)
        u = -u;
      V lateral = ortho(g.pads[idx].axis.cross(g.pads[idx].palmar), u);
      std::vector<double> r;
      double lo = INFINITY, hi = -INFINITY;
      Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> cap_delta(
          pts.size(), 3);
      for (size_t i = 0; i < pts.size(); ++i)
        cap_delta.row(i) = pts[i] - c;
      auto cap_t = geometry_backend::project_rows(cap_delta, u);
      auto cap_r = geometry_backend::project_rows(cap_delta, lateral);
      for (size_t i = 0; i < pts.size(); ++i) {
        lo = std::min(lo, cap_t[i]);
        hi = std::max(hi, cap_t[i]);
        r.push_back(std::abs(cap_r[i]));
      }
      std::sort(r.begin(), r.end());
      double h = (r.size() - 1) * p.capsule_radius_percentile / 100.;
      int a = std::floor(h), b = std::ceil(h);
      double radius = r[a] + (h - a) * (r[b] - r[a]);
      double l = lo + radius, rr = hi - radius;
      if (l > rr)
        l = rr = .5 * (lo + hi);
      g.capsules.push_back({g.pads[idx].link, c + l * u, c + rr * u, radius});
      cap_fingers.push_back(f);
      cap_segment.push_back(seg);
    }
  g.finger_pairs = 10;
  for (int a = 0; a < 5; ++a)
    for (int b = a + 1; b < 5; ++b)
      for (int i = 0; i < int(g.capsules.size()); ++i)
        if (cap_fingers[i] == a)
          for (int j = 0; j < int(g.capsules.size()); ++j)
            if (cap_fingers[j] == b)
              g.self_pairs.push_back({i, j});
  std::set<std::string> owned;
  for (auto &[owner, comps] : s.components)
    for (auto &c : comps)
      if (c != owner)
        owned.insert(c);
  for (auto &l : g.link_names)
    if (!owned.contains(l) && !mesh(l, true).faces.empty()) {
      auto [ms, names] = pad_meshes(l, true);
      auto pts = hand_sample_union(ms, p.surface_spacing, 0, p.seed);
      for (size_t k = 0; k < pts.points.size(); ++k) {
        g.surface.push_back({li.at(l), pts.points[k]});
        out.surface_normals.push_back(pts.normals[k]);
      }
    }
  auto palm_mesh = mesh(s.palm_link, false);
  out.palm_hull_vertices = palm_mesh.vertices;
  out.palm_normal = local(s.palm_link, palm);
  g.palm_link = li.at(s.palm_link);
  g.palm_planes = hull(palm_mesh.vertices);
  if (s.palm_hull_max_planes > 0 &&
      int(g.palm_planes.size()) > s.palm_hull_max_planes) {
    std::vector<DexterousHandPlane> q;
    for (int i : farthest(g.palm_planes, s.palm_hull_max_planes)) {
      auto e = g.palm_planes[i];
      double d = -INFINITY;
      for (auto &v : palm_mesh.vertices)
        d = std::max(d, v.dot(e.normal));
      e.offset = -d;
      q.push_back(e);
    }
    g.palm_planes = std::move(q);
  }
  for (int i : farthest(g.palm_planes, 64))
    g.palm_coarse_planes.push_back(g.palm_planes[i]);
  for (int i = 0; i < int(g.capsules.size()); ++i) {
    auto &c = g.capsules[i];
    if (!contains(s.palm_test_segments, segments[cap_segment[i]]) ||
        contains(s.palm_test_exclude, g.link_names[c.link]))
      continue;
    DexterousHandPalmTest t;
    t.link = c.link;
    t.cover_radius = 0;
    for (int k = 0; k < 5; ++k)
      t.axis.push_back(c.p0 + (double(k) / 4) * (c.p1 - c.p0));
    for (auto &v : g.surface)
      if (v.link == c.link) {
        t.points.push_back(v.point);
        double d = INFINITY;
        for (auto &a : t.axis)
          d = std::min(d, (v.point - a).norm());
        t.cover_radius = std::max(t.cover_radius, d);
      }
    need(!t.points.empty(), "empty palm test");
    g.palm_tests.push_back(std::move(t));
  }
  size_t maxpoints = 0;
  for (auto &t : g.palm_tests)
    maxpoints = std::max(maxpoints, t.points.size());
  for (auto &t : g.palm_tests)
    t.points.resize(maxpoints, t.points.front());
  return out;
}
} // namespace htmr::emr
