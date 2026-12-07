#include "robot_model.hpp"
#include "emr/config/registry.hpp"
#include "emr/hoi/head_evaluator.hpp"
#include <algorithm>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cmath>
#include <fstream>
#include <limits>
#include <mujoco/mujoco.h>
#include <numbers>
#include <set>
#include <sstream>
#include <stdexcept>
extern "C" {
#include <libqhull_r/qhull_ra.h>
}

namespace htmr::emr::eval {
namespace {
using V = umr::Value;
using Pair = std::pair<int, int>;
using NamePair = std::pair<std::string, std::string>;
using Soles = std::array<std::vector<SolePoint>, 2>;
using RowMatrix3 = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
const V &field(const V &v, const std::string &name) {
  auto p = v.find(name);
  if (!p)
    throw std::invalid_argument("Evaluation config missing field: " + name);
  return *p;
}
std::string string(const V &v) {
  if (v.kind != V::Kind::String)
    throw std::invalid_argument("Evaluation config expected string");
  return v.text;
}
double number(const V &v) {
  if (v.kind == V::Kind::Integer)
    return std::stod(v.text);
  if (v.kind == V::Kind::Float)
    return v.real;
  throw std::invalid_argument("Evaluation config expected number");
}
std::string option(const V &v, const char *key, const char *fallback) {
  auto p = v.find(key);
  return p ? string(*p) : fallback;
}
int required_id(const mjModel &m, mjtObj type, const std::string &name) {
  int id = mj_name2id(&m, type, name.c_str());
  if (id < 0)
    throw std::invalid_argument("Evaluation model missing: " + name);
  return id;
}
V read_config(const std::filesystem::path &p) {
  std::ifstream f(p);
  if (!f)
    throw std::runtime_error("Evaluation config not found: " + p.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
}
// SciPy ConvexHull in 3D uses Qt and returns vertices sorted by input index.
std::vector<int> hull_vertices(const mjModel &m, int mesh) {
  int start = m.mesh_vertadr[mesh], count = m.mesh_vertnum[mesh];
  std::vector<double> xyz(3 * size_t(count));
  for (size_t i = 0; i < xyz.size(); ++i)
    xyz[i] = m.mesh_vert[3 * start + i];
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
  char flags[] = "qhull Qt";
  if (qh_new_qhull(qh, 3, count, xyz.data(), False, flags, nullptr, stderr))
    throw std::runtime_error("Evaluation sole mesh convex hull failed");
  std::vector<int> indices;
  vertexT *vertex;
  FORALLvertices indices.push_back(qh_pointid(qh, vertex->point));
  std::sort(indices.begin(), indices.end());
  return indices;
}
std::vector<SolePoint> geom_points(const mjModel &m, int g) {
  std::vector<SolePoint> out;
  auto add = [&](double x, double y, double z, double radius = 0.) {
    out.push_back({Eigen::Vector3d(x, y, z), radius, g});
  };
  const auto *s = m.geom_size + 3 * g;
  switch (m.geom_type[g]) {
  case mjGEOM_SPHERE:
    add(0, 0, 0, s[0]);
    break;
  case mjGEOM_CAPSULE:
    add(0, 0, -s[1], s[0]);
    add(0, 0, s[1], s[0]);
    break;
  case mjGEOM_BOX:
    for (int x : {-1, 1})
      for (int y : {-1, 1})
        for (int z : {-1, 1})
          add(x * s[0], y * s[1], z * s[2]);
    break;
  case mjGEOM_CYLINDER: {
    constexpr double pi = std::numbers::pi;
    double r = s[0] / std::cos(pi / 32);
    for (int z : {-1, 1})
      for (int k = 0; k < 32; ++k) {
        double a = 2 * pi * (k + .5) / 32;
        add(r * std::cos(a), r * std::sin(a), z * s[1]);
      }
    break;
  }
  case mjGEOM_MESH: {
    int mesh = m.geom_dataid[g], start = m.mesh_vertadr[mesh];
    for (int i : hull_vertices(m, mesh)) {
      const auto *p = m.mesh_vert + 3 * (start + i);
      add(p[0], p[1], p[2]);
    }
    break;
  }
  default:
    throw std::invalid_argument("Unsupported evaluation sole geom type: " +
                                std::to_string(m.geom_type[g]));
  }
  return out;
}
// Parse all joint elements just as ElementTree root.iter("joint") does.
void velocity_entries(const boost::property_tree::ptree &tree,
                      std::map<std::string, double> &values) {
  for (const auto &[tag, node] : tree) {
    if (tag == "joint") {
      auto v = node.get_optional<std::string>("limit.<xmlattr>.velocity");
      if (v) {
        double speed = std::stod(*v);
        if (speed > 0)
          values[node.get<std::string>("<xmlattr>.name")] = speed;
      }
    }
    velocity_entries(node, values);
  }
}
} // namespace

struct RobotModel::Impl {
  hoi::NativeHeadEvaluator evaluator;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data;
  V config;
  std::vector<int> qpos_adr;
  int free_adr = -1, root = -1, tree_distance = 2;
  double base_height = 0;
  std::map<std::string, int> keypoints;
  std::array<int, 2> feet;
  std::set<int> floor, eval_geoms, bench_geoms, bench_foot;
  Soles soles, bench_soles;
  std::set<Pair> excluded, bench_excluded;

  Impl(hoi::NativeHeadEvaluator e, V cfg)
      : evaluator(std::move(e)),
        data(mj_makeData(&evaluator.model()), mj_deleteData),
        config(std::move(cfg)) {
    if (!data)
      throw std::runtime_error("Cannot allocate MuJoCo evaluation data");
  }
  const mjModel &model() const { return evaluator.model(); }
  void set_qpos(const Eigen::Ref<const Eigen::VectorXd> &q) {
    const auto &m = model();
    std::copy(m.qpos0, m.qpos0 + m.nq, data->qpos);
    for (int k = 0; k < 7; ++k)
      data->qpos[free_adr + k] = q[k];
    for (size_t j = 0; j < qpos_adr.size(); ++j)
      data->qpos[qpos_adr[j]] = q[7 + j];
    mj_kinematics(&m, data.get());
  }
  void zero(double height) {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(7 + qpos_adr.size());
    q[2] = height;
    q[3] = 1.;
    set_qpos(q);
  }
  Soles make_soles(const std::string &mode) const {
    const auto &m = model();
    Soles out;
    for (int side = 0; side < 2; ++side) {
      std::vector<int> col, vis, spheres;
      for (int g : evaluator.collision_geoms())
        if (m.geom_bodyid[g] == feet[side]) {
          col.push_back(g);
          if (m.geom_type[g] == mjGEOM_SPHERE)
            spheres.push_back(g);
        }
      for (int g : evaluator.visual_geoms())
        if (m.geom_bodyid[g] == feet[side] && m.geom_type[g] == mjGEOM_MESH)
          vis.push_back(g);
      bool visual =
          mode == "visual" || (mode == "auto" && !vis.empty() && !col.empty() &&
                               spheres.size() == col.size());
      const auto &use = visual ? vis : (spheres.empty() ? col : spheres);
      if (use.empty())
        throw std::invalid_argument(
            "Foot has no " + std::string(visual ? "visual" : "collision") +
            " geoms: " + mj_id2name(&m, mjOBJ_BODY, feet[side]));
      for (int g : use) {
        auto points = geom_points(m, g);
        out[side].insert(out[side].end(), points.begin(), points.end());
      }
    }
    return out;
  }
  std::vector<int> ancestors(int b) const {
    std::vector<int> out{b};
    while (b) {
      b = model().body_parentid[b];
      out.push_back(b);
    }
    return out;
  }
  int distance(int a, int b) const {
    auto aa = ancestors(a), bb = ancestors(b);
    for (size_t i = 0; i < aa.size(); ++i) {
      auto p = std::find(bb.begin(), bb.end(), aa[i]);
      if (p != bb.end())
        return int(i + (p - bb.begin()));
    }
    throw std::logic_error("Disconnected MuJoCo body tree");
  }
  std::set<Pair> exclusions(const std::set<int> &geoms) {
    const auto &m = model();
    std::set<Pair> result;
    std::set<int> bodies;
    for (int g : geoms)
      bodies.insert(m.geom_bodyid[g]);
    for (auto a = bodies.begin(); a != bodies.end(); ++a)
      for (auto b = std::next(a); b != bodies.end(); ++b)
        if (distance(*a, *b) <= tree_distance)
          result.emplace(*a, *b);
    zero(2.);
    mj_collision(&m, data.get());
    for (int k = 0; k < data->ncon; ++k) {
      const auto &c = data->contact[k];
      if (geoms.contains(c.geom1) && geoms.contains(c.geom2))
        result.insert(
            std::minmax(m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]));
    }
    return result;
  }
  GeometryTrajectory allocate(const Soles &points, Eigen::Index frames) const {
    GeometryTrajectory out;
    const auto n = std::max(points[0].size(), points[1].size());
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int side = 0; side < 2; ++side) {
      out.foot_points[side].assign(frames, Matrix::Constant(n, 3, nan));
      out.foot_radius[side] = Eigen::VectorXd::Constant(n, nan);
      for (size_t i = 0; i < points[side].size(); ++i)
        out.foot_radius[side][i] = points[side][i].radius;
    }
    out.floor_pen_body = Eigen::VectorXd::Zero(frames);
    out.self_pen = Eigen::VectorXd::Zero(frames);
    return out;
  }
  void world_soles(const Soles &points, GeometryTrajectory &out,
                   Eigen::Index frame) const {
    for (int side = 0; side < 2; ++side)
      for (size_t i = 0; i < points[side].size(); ++i) {
        const auto &p = points[side][i];
        Eigen::Map<const RowMatrix3> rot(data->geom_xmat + 9 * p.geom);
        Eigen::Map<const Eigen::Vector3d> pos(data->geom_xpos + 3 * p.geom);
        out.foot_points[side][frame].row(i) = (pos + rot * p.local).transpose();
      }
  }
};

RobotModel::RobotModel(const std::filesystem::path &configs,
                       const std::filesystem::path &assets,
                       const std::string &robot,
                       const std::string &geometry_override) {
  std::filesystem::path path(robot);
  if (!std::filesystem::exists(path)) {
    if (path.extension().empty())
      path = std::filesystem::path("robots") / (robot + ".json");
    EmrRoots roots;
    roots.config = configs;
    path = resolve_emr_config(roots, path.generic_string());
  }
  V cfg = read_config(path);
  if (!geometry_override.empty()) {
    auto evaluation = cfg.find("evaluation") ? *cfg.find("evaluation") : V::object();
    evaluation.set("geometry", V::string(geometry_override));
    cfg.set("evaluation", evaluation);
  }
  std::string composed_urdf;
  auto build = [&]() -> hoi::NativeHeadEvaluator {
    auto ev = cfg.find("evaluation");
    if (option(cfg, "kind", "") == "humanoid_with_hands" ||
        (ev && option(*ev, "builder", "") == "humanoid_with_hands")) {
      auto source =
          option(cfg, "kind", "") == "humanoid_with_hands"
              ? path
              : std::filesystem::path(string(field(*ev, "hoi_config")));
      if (!std::filesystem::exists(source))
        source = configs / source;
      auto combined = hoi::compose_hoi_robot(source, configs, assets);
      if (!geometry_override.empty()) {
        auto evaluation = combined.humanoid.find("evaluation") ? *combined.humanoid.find("evaluation") : V::object();
        evaluation.set("geometry", V::string(geometry_override));
        combined.humanoid.set("evaluation", evaluation);
      }
      composed_urdf = combined.urdf;
      // A cached composed config can override evaluation geometry/keypoints.
      if (ev && option(cfg, "kind", "") != "humanoid_with_hands") {
        auto evaluation = *ev;
        evaluation.set("hoi_config", V::string(source.string()));
        combined.humanoid.set("evaluation", evaluation);
      }
      cfg = combined.humanoid;
      return hoi::compose_head_evaluator(configs, assets, combined);
    }
    const V *model = ev ? ev->find("model") : nullptr;
    auto usable = [](const V *v) {
      return v && v->kind == V::Kind::String && !v->text.empty();
    };
    if (!usable(model))
      model = cfg.find("mjcf");
    if (!usable(model))
      model = cfg.find("urdf");
    if (!usable(model))
      throw std::invalid_argument("Evaluation model path missing");
    return hoi::load_head_evaluator(assets / string(*model), cfg);
  };
  auto evaluator = build();
  impl_ = std::make_unique<Impl>(std::move(evaluator), std::move(cfg));
  auto &p = *impl_;
  const auto &m = p.model();
  const V empty = V::object();
  const V &ev =
      p.config.find("evaluation") ? *p.config.find("evaluation") : empty;
  for (const auto &[name, child] : field(p.config, "joint_to_child").entries) {
    joint_names.push_back(name);
    int j = required_id(m, mjOBJ_JOINT, name);
    if (m.jnt_type[j] != mjJNT_HINGE && m.jnt_type[j] != mjJNT_SLIDE)
      throw std::invalid_argument(
          "Evaluation joint must have one coordinate: " + name);
    p.qpos_adr.push_back(m.jnt_qposadr[j]);
  }
  limits.resize(joint_names.size(), 2);
  for (size_t i = 0; i < joint_names.size(); ++i) {
    int j = required_id(m, mjOBJ_JOINT, joint_names[i]);
    limits(i, 0) = m.jnt_range[2 * j];
    limits(i, 1) = m.jnt_range[2 * j + 1];
  }
  boost::property_tree::ptree urdf;
  if (composed_urdf.empty())
    boost::property_tree::read_xml(
        (assets / string(field(p.config, "urdf"))).string(), urdf);
  else {
    std::istringstream in(composed_urdf);
    boost::property_tree::read_xml(in, urdf);
  }
  std::map<std::string, double> velocities;
  velocity_entries(urdf, velocities);
  vel_limits = Eigen::VectorXd::Constant(
      joint_names.size(), std::numeric_limits<double>::infinity());
  for (size_t i = 0; i < joint_names.size(); ++i)
    if (auto it = velocities.find(joint_names[i]); it != velocities.end())
      vel_limits[i] = it->second;
  for (int j = 0; j < m.njnt; ++j)
    if (m.jnt_type[j] == mjJNT_FREE) {
      p.free_adr = m.jnt_qposadr[j];
      break;
    }
  if (p.free_adr < 0)
    throw std::invalid_argument("Evaluation model has no free joint");
  p.root = required_id(m, mjOBJ_BODY, string(field(p.config, "root_link")));
  p.base_height = number(field(p.config, "default_base_height"));
  if (auto kp = ev.find("keypoints"))
    for (const auto &[key, body] : kp->entries)
      p.keypoints.emplace(key, required_id(m, mjOBJ_BODY, string(body)));
  for (int g = 0; g < m.ngeom; ++g)
    if (m.geom_type[g] == mjGEOM_PLANE)
      p.floor.insert(g);
  for (int g : p.evaluator.collision_geoms())
    p.bench_geoms.insert(g);
  p.eval_geoms = p.bench_geoms;
  for (int g : p.evaluator.supplement_geoms())
    p.eval_geoms.insert(g);
  int side = 0;
  for (const auto *name : {"left_foot", "right_foot"}) {
    auto joint = string(
        field(field(field(p.config, "end_effectors"), name), "parent_joint"));
    p.feet[side++] = required_id(
        m, mjOBJ_BODY, string(field(field(p.config, "joint_to_child"), joint)));
  }
  std::string foot_mode = option(ev, "foot_geometry", "auto");
  if (foot_mode != "auto" && foot_mode != "collision" && foot_mode != "visual")
    throw std::invalid_argument("Invalid evaluation foot geometry: " +
                                foot_mode);
  p.bench_soles = p.make_soles("collision");
  p.soles = p.make_soles(foot_mode);
  for (const auto &foot : p.bench_soles)
    for (const auto &point : foot)
      p.bench_foot.insert(point.geom);
  if (auto d = ev.find("self_collision_tree_distance"))
    p.tree_distance = int(number(*d));
  p.bench_excluded = p.exclusions(p.bench_geoms);
  p.excluded = p.exclusions(p.eval_geoms);
}
RobotModel::~RobotModel() = default;
RobotModel::RobotModel(RobotModel &&) noexcept = default;
RobotModel &RobotModel::operator=(RobotModel &&) noexcept = default;

std::map<std::string, Matrix> RobotModel::zero_pose_keypoints() {
  auto &p = *impl_;
  p.zero(p.base_height);
  std::map<std::string, Matrix> out;
  for (const auto &[name, b] : p.keypoints)
    out[name] =
        Eigen::Map<const Eigen::Vector3d>(p.data->xpos + 3 * b).transpose();
  return out;
}
std::map<std::string, Matrix> RobotModel::zero_pose_body_positions() {
  impl_->zero(impl_->base_height);
  std::map<std::string, Matrix> out;
  for (int b = 1; b < impl_->model().nbody; ++b) {
    if (const char *name = mj_id2name(&impl_->model(), mjOBJ_BODY, b))
      out[name] = Eigen::Map<const Eigen::Vector3d>(impl_->data->xpos + 3*b).transpose();
  }
  return out;
}
RobotTrajectory RobotModel::run(const Matrix &q) {
  auto &p = *impl_;
  const auto &m = p.model();
  auto &d = *p.data;
  if (q.cols() != Eigen::Index(7 + p.qpos_adr.size()))
    throw std::invalid_argument(
        "Evaluation q must have 7+n columns (xyz, wxyz, joints)");
  RobotTrajectory out;
  for (const auto &[name, b] : p.keypoints)
    out.keypoints[name] = Matrix::Zero(q.rows(), 3);
  out.pelvis_rot.resize(q.rows());
  out.evaluation = p.allocate(p.soles, q.rows());
  out.bench = p.allocate(p.bench_soles, q.rows());
  for (Eigen::Index frame = 0; frame < q.rows(); ++frame) {
    p.set_qpos(q.row(frame).transpose());
    for (const auto &[name, b] : p.keypoints)
      out.keypoints.at(name).row(frame) =
          Eigen::Map<const Eigen::Vector3d>(d.xpos + 3 * b).transpose();
    out.pelvis_rot[frame] = Eigen::Map<const RowMatrix3>(d.xmat + 9 * p.root);
    p.world_soles(p.soles, out.evaluation, frame);
    p.world_soles(p.bench_soles, out.bench, frame);
    mj_collision(&m, &d);
    std::set<NamePair> seen, bench_seen;
    for (int k = 0; k < d.ncon; ++k) {
      const auto &c = d.contact[k];
      if (c.dist >= 0)
        continue;
      int g1 = c.geom1, g2 = c.geom2;
      // Flex contacts have no rigid geom; evaluation models use rigid geoms.
      if (g1 < 0 || g2 < 0)
        continue;
      if (p.floor.contains(g1) || p.floor.contains(g2)) {
        int other = p.floor.contains(g1) ? g2 : g1;
        int body = m.geom_bodyid[other];
        if (p.eval_geoms.contains(other) && body != p.feet[0] &&
            body != p.feet[1])
          out.evaluation.floor_pen_body[frame] =
              std::max(out.evaluation.floor_pen_body[frame], -c.dist);
        if (p.bench_geoms.contains(other) && !p.bench_foot.contains(other))
          out.bench.floor_pen_body[frame] =
              std::max(out.bench.floor_pen_body[frame], -c.dist);
        continue;
      }
      Pair bodies = std::minmax(m.geom_bodyid[g1], m.geom_bodyid[g2]);
      auto body_name = [&](int b) {
        const char *s = mj_id2name(&m, mjOBJ_BODY, b);
        return std::string(s ? s : "");
      };
      NamePair names{body_name(bodies.first), body_name(bodies.second)};
      if (p.eval_geoms.contains(g1) && p.eval_geoms.contains(g2) &&
          !p.excluded.contains(bodies)) {
        out.evaluation.self_pen[frame] =
            std::max(out.evaluation.self_pen[frame], -c.dist);
        seen.insert(names);
      }
      if (p.bench_geoms.contains(g1) && p.bench_geoms.contains(g2) &&
          !p.bench_excluded.contains(bodies)) {
        out.bench.self_pen[frame] =
            std::max(out.bench.self_pen[frame], -c.dist);
        bench_seen.insert(names);
      }
    }
    auto record = [](GeometryTrajectory &geometry,
                     const std::set<NamePair> &pairs) {
      for (const auto &key : pairs) {
        auto [it, inserted] = geometry.self_pairs.try_emplace(key, 0);
        if (inserted)
          geometry.self_pair_order.push_back(key);
        ++it->second;
      }
    };
    record(out.evaluation, seen);
    record(out.bench, bench_seen);
  }
  return out;
}

const mjModel_ &RobotModel::mj_model() const { return impl_->model(); }
mjData_ &RobotModel::mj_data() { return *impl_->data; }
void RobotModel::set_qpos(const Eigen::Ref<const Eigen::VectorXd> &q) {
  if (q.size() != 7 + Eigen::Index(joint_names.size()) || !q.allFinite())
    throw std::invalid_argument("invalid evaluation pose");
  impl_->set_qpos(q);
}
const std::set<int> &RobotModel::evaluation_geoms() const { return impl_->eval_geoms; }
const std::vector<int> &RobotModel::visual_geoms() const { return impl_->evaluator.visual_geoms(); }
const std::set<int> &RobotModel::floor_geoms() const { return impl_->floor; }
const std::set<std::pair<int,int>> &RobotModel::excluded_body_pairs() const { return impl_->excluded; }
std::array<int,2> RobotModel::foot_bodies() const { return impl_->feet; }
std::set<int> RobotModel::foot_geoms() const {
  std::set<int> result;
  for (const auto &sole : impl_->soles)
    for (const auto &point : sole)
      result.insert(point.geom);
  return result;
}
int RobotModel::root_body() const { return impl_->root; }
std::string RobotModel::head_mesh_name() const {
  auto ev = impl_->config.find("evaluation");
  return ev ? option(*ev, "head_mesh", "head_link") : "head_link";
}
std::vector<SolePoint> RobotModel::geometry_points(int geom) const {
  if (geom < 0 || geom >= impl_->model().ngeom)
    throw std::invalid_argument("invalid evaluation geom");
  return geom_points(impl_->model(), geom);
}
} // namespace htmr::emr::eval
