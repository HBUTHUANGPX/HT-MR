#include "head_avoidance.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <memory>
#include <mujoco/mujoco.h>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
using J = nlohmann::json;
Vec3 v3(const J &j) { return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()}; }
Points pts(const J &j) {
  Points p;
  for (auto &v : j)
    p.push_back(v3(v));
  return p;
}
Matrix matrix(const J &j) {
  Matrix m(j.size(), j.empty() ? 0 : j[0].size());
  for (int i = 0; i < m.rows(); ++i)
    for (int k = 0; k < m.cols(); ++k)
      m(i, k) = j[i][k];
  return m;
}
std::vector<Pose> poses(const J &j) {
  std::vector<Pose> p;
  for (auto &x : j)
    p.push_back(matrix(x));
  return p;
}
Vector vec(const J &j) {
  Vector v(j.size());
  for (int i = 0; i < v.size(); ++i)
    v[i] = j[i];
  return v;
}
size_t total = 0, bad = 0;
std::string context;
size_t localbad = 0;
void check(double a, double b) {
  ++total;
  if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
    ++bad;
    if (localbad++ == 0)
      std::cerr << context << " first got " << std::hexfloat << a << " expected " << b
                << std::defaultfloat << '\n';
  }
}
void ck(const std::string &n, const Matrix &a, const J &b) {
  context = n;
  localbad = 0;
  auto e = matrix(b);
  if (e.rows() != a.rows() || e.cols() != a.cols())
    throw std::runtime_error(n + " shape");
  for (int i = 0; i < a.rows(); ++i)
    for (int k = 0; k < a.cols(); ++k)
      check(a(i, k), e(i, k));
  std::cout << n << " mismatch=" << localbad << '\n';
}
void ck(const std::string &n, const Points &a, const J &b) {
  Matrix m(a.size(), 3);
  for (int i = 0; i < m.rows(); ++i)
    m.row(i) = a[i];
  ck(n, m, b);
}
void cv(const std::string &n, const Vector &a, const J &b) {
  context = n;
  localbad = 0;
  if (a.size() != int(b.size()))
    throw std::runtime_error(n + " shape");
  for (int i = 0; i < a.size(); ++i)
    check(a[i], b[i]);
  std::cout << n << " mismatch=" << localbad << '\n';
}
void co(const std::string &n, const HeadOffsetResult &a, const J &b) {
  if (bool(a.offset) != !b.is_null())
    throw std::runtime_error(n + " optional mismatch");
  if (a.offset)
    ck(n, *a.offset, b);
}
int check_mujoco(const J &j) {
  StandardHead s;
  s.box_min = v3(j["standard"]["box"][0]);
  s.box_max = v3(j["standard"]["box"][1]);
  s.eye_distance = j["standard"]["eye_dist"];
  for (auto it = j["standard"]["points"].begin(); it != j["standard"]["points"].end(); ++it)
    s.points[it.key()] = v3(it.value());
  for (const auto &c : j["cases"]) {
    char error[2048] = {};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
        mj_loadXML(c["xml"].get<std::string>().c_str(), nullptr, error, sizeof(error)),
        mj_deleteModel);
    if (!m)
      throw std::runtime_error(error);
    std::vector<int> geoms = c["geoms"].get<std::vector<int>>();
    Landmarks labels;
    if (!c["labels"].is_null())
      for (auto it = c["labels"].begin(); it != c["labels"].end(); ++it)
        labels[it.key()] = v3(it.value());
    auto cfg = head_avoidance_options(umr::parse_json(c["config"].dump()));
    auto h = robot_head_from_mujoco(*m, "torso_link", "head_link", geoms, s, labels, cfg);
    if (!h)
      throw std::runtime_error("missing actual head");
    const auto &e = c["head"];
    cv("actual center", h->center, e["center"]);
    cv("actual eye", h->eye, e["eye"]);
    ck("actual hull", h->hull.points, e["points"]);
    ck("actual planes", h->hull.planes, e["planes"]);
    for (const auto &[name, p] : h->fit)
      cv("actual fitted " + name, p, e["fit"][name]);
    if (h->fixed_joints != e["fixed_joints"].get<std::vector<std::string>>())
      throw std::runtime_error("head joint ancestry");
    if (h->pieces.size() != e["pieces"].size())
      throw std::runtime_error("actual slab count");
    for (size_t k = 0; k < h->pieces.size(); ++k) {
      ck("actual slab", h->pieces[k].points, e["pieces"][k][0]);
      ck("actual slab planes", h->pieces[k].planes, e["pieces"][k][1]);
    }
    if (robot_head_from_mujoco(*m, "torso_link", "absent_mesh", geoms, s))
      throw std::runtime_error("absent head should be optional");
  }
  std::cout << total << " values, " << bad << " mismatch\n";
  return bad ? 1 : 0;
}
int check_robot(const J &j) {
  auto r = htmr::emr::RobotKinematics::from_urdf(j["robot_urdf"],
                                                 j["joint_order"].get<std::vector<std::string>>());
  auto q = matrix(j["q"]);
  auto out = head_robot_frames(r, q, "torso_link");
  for (size_t t = 0; t < out.torso.size(); ++t) {
    ck("robot adapter torso", out.torso[t], j["torso"][t]);
    ck("robot adapter topology", out.topology[t], j["topology"][t]);
  }
  bool rejected = false;
  try {
    head_robot_frames(r, Matrix::Zero(1, q.cols() - 1), "torso_link");
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  if (!rejected)
    throw std::runtime_error("robot adapter accepted wrong q width");
  q(0, 0) = std::numeric_limits<double>::quiet_NaN();
  rejected = false;
  try {
    head_robot_frames(r, q, "torso_link");
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  if (!rejected)
    throw std::runtime_error("robot adapter accepted NaN q");
  std::cout << total << " values, " << bad << " mismatch\n";
  return bad ? 1 : 0;
}
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      return 2;
    std::ifstream f(argv[1]);
    J j;
    f >> j;
    if (j.contains("robot_urdf"))
      return check_robot(j);
    if (!j.contains("geometry"))
      return check_mujoco(j);
    auto &g = j["geometry"];
    StandardHead s;
    s.box_min = v3(j["standard"]["box"][0]);
    s.box_max = v3(j["standard"]["box"][1]);
    s.eye_distance = j["standard"]["eye_dist"];
    for (auto it = j["standard"]["points"].begin(); it != j["standard"]["points"].end(); ++it)
      s.points[it.key()] = v3(it.value());
    RawMesh mesh;
    mesh.vertices = pts(g["points"]);
    for (auto x : g["faces"])
      mesh.faces.emplace_back(x[0].get<int>(), x[1].get<int>(), x[2].get<int>());
    auto raw = prepare_robot_head(mesh, v3(g["center"]), s);
    ck("raw hull points", raw.hull.points, g["hull_points"]);
    ck("raw hull planes", raw.hull.planes, g["planes"]);
    if (raw.pieces.size() != g["pieces"].size())
      throw std::runtime_error("slab count");
    for (size_t k = 0; k < raw.pieces.size(); ++k) {
      ck("slab points " + std::to_string(k), raw.pieces[k].points, g["pieces"][k][0]);
      ck("slab planes " + std::to_string(k), raw.pieces[k].planes, g["pieces"][k][1]);
    }
    int idx = 0;
    for (const auto &c : j["cases"]) {
      std::cout << "CASE " << idx++ << '\n';
      auto cfg = head_avoidance_options(umr::parse_json(c["config"].dump()));
      auto hg = prepare_robot_head(mesh, v3(g["center"]), s, {}, cfg);
      HeadAvoidance a(hg, cfg);
      ObjectClip clip;
      clip.object_poses = poses(c["object_poses"]);
      for (auto p : c["parts"])
        clip.parts.push_back({pts(p["vertices"]), poses(p["poses"])});
      if (!c["table_vertices"].is_null())
        clip.table = Table{pts(c["table_vertices"]), poses(c["table_poses"])};
      HeadHumanFrames h;
      h.head = pts(c["head"]);
      h.eyes = pts(c["eyes"]);
      for (auto x : c["head_rotation"])
        h.head_rotation.push_back(matrix(x));
      for (auto x : c["human_topology"])
        h.topology.push_back(pts(x));
      htmr::emr::HumanMotion body;
      body.joint_names = {"pelvis",     "spine3",          "left_shoulder",   "right_shoulder",
                          "left_elbow", "right_elbow",     "left_hip",        "right_hip",
                          "left_knee",  "right_knee",      "left_ankle",      "right_ankle",
                          "head",       "left_eye_smplhf", "right_eye_smplhf"};
      body.parents.assign(15, -1);
      for (size_t t = 0; t < h.head.size(); ++t) {
        for (int k = 0; k < 12; ++k) {
          body.positions.push_back(h.topology[t][k]);
          body.rotations.push_back(Mat3::Identity());
        }
        body.positions.push_back(h.head[t]);
        body.rotations.push_back(h.head_rotation[t]);
        for (int k = 0; k < 2; ++k) {
          body.positions.push_back(h.eyes[t]);
          body.rotations.push_back(Mat3::Identity());
        }
      }
      body.rest_positions.assign(body.positions.begin(), body.positions.begin() + 15);
      auto adapted = head_human_frames(body, s, cfg.topo_head);
      ck("human adapter head", adapted.head, c["head"]);
      ck("human adapter eyes", adapted.eyes, c["eyes"]);
      for (size_t t = 0; t < h.head.size(); ++t)
        ck("human adapter topology", adapted.topology[t], c["human_topology"][t]);
      HeadRobotFrames r;
      r.torso = poses(c["torso"]);
      for (auto x : c["robot_topology"])
        r.topology.push_back(pts(x));
      auto delta = pts(c["delta"]);
      std::vector<unsigned char> mask;
      for (bool v : c["frames"])
        mask.push_back(v);
      SceneMap scene;
      scene.scale = c["scale"];
      scene.offset = v3(c["scene_offset"]);
      Mat3 off = matrix(c["rotation_offset"]);
      HeadObjectGeometry og;
      if (c.contains("decomposition")) {
        for (const auto &part : c["decomposition"]) {
          std::vector<Points> ps;
          for (const auto &p : part)
            ps.push_back(pts(p));
          og.decomposition.push_back(ps);
        }
        og.open_cavity = c["open_cavity"];
      }
      cv("push", a.head_push(clip, og, r, delta, mask), c["push"]);
      ck("clear", a.head_clear(clip, og, r, delta, mask), c["clear"]);
      ck("repush", a.head_repush(clip, og, r, delta, mask).extra, c["repush"]);
      co("offset", a.head_offset(clip, og, scene, h, r, off, delta), c["offset"]);
      cv("lift", a.lift_weight(clip), c["lift"]);
      ck("laplacian", head_laplacian_topology(pts(c["laplacian_points"]), 5), c["laplacian"]);
      co("topology", a.topology_offset(clip, scene, h, r, delta, vec(c["held"])), c["topology"]);
      auto tr = a.head_turn(h, r, off, vec(c["hw"]));
      for (size_t t = 0; t < tr.transforms.size(); ++t)
        ck("turn", tr.transforms[t], c["turn"][t]);
      co("turned offset", a.head_offset(clip, og, scene, h, r, off, delta, false, tr.rotations),
         c["turned_offset"]);
      if (c.contains("pin")) {
        auto pin = a.head_pin(r, vec(c["hw"]));
        for (size_t t = 0; t < pin.torso.size(); ++t)
          ck("pin", pin.torso[t], c["pin"][t]);
      }
      if (c.contains("topology_stage")) {
        int solves = 0, updates = 0;
        HeadTopologyCallbacks cb;
        cb.solve_body_only = [&]() {
          ++solves;
          return r;
        };
        cb.retarget_palms = [&](const Points &, std::span<const Pose>) { ++updates; };
        auto stage = a.apply_topology_and_head_turn(clip, og, scene, h, off, delta, vec(c["held"]),
                                                    c["articulated"], cb);
        const auto &e = c["topology_stage"];
        if (solves != e["body_calls"].get<int>())
          throw std::runtime_error("body-only callback count");
        ck("topology stage delta", stage.delta, e["delta"]);
        for (size_t t = 0; t < stage.clip.object_poses.size(); ++t)
          ck("topology stage object", stage.clip.object_poses[t], e["object_poses"][t]);
        for (size_t k = 0; k < stage.clip.parts.size(); ++k)
          for (size_t t = 0; t < stage.clip.object_poses.size(); ++t)
            ck("topology stage part", stage.clip.parts[k].poses[t], e["part_poses"][t][k]);
        if (bool(stage.accepted_turn) != !e["turn"].is_null())
          throw std::runtime_error("accepted turn mismatch");
      }
      if (c.contains("relation")) {
        const auto &e = c["relation"];
        size_t calls = 0, updates = 0;
        std::optional<HeadPin> pin;
        HeadRelationCallbacks cb;
        cb.update_targets = [&](const Points &, const std::optional<HeadPin> &p) {
          ++updates;
          pin = p;
        };
        cb.solve = [&](const Points &d, bool update) {
          if (calls >= e["calls"].size())
            throw std::runtime_error("too many relation solves");
          const auto &v = e["calls"][calls++];
          ck("relation solve delta", d, v["delta"]);
          if (update != v["update"].get<bool>())
            throw std::runtime_error("relation solve update flag");
          auto solved = r;
          if (v.contains("torso"))
            solved.torso = poses(v["torso"]);
          return solved;
        };
        auto stage = a.apply_head_relation(clip, og, scene, h, r, off, delta, vec(c["hw"]), cb);
        if (e.contains("diagnostics")) {
          size_t expected_updates = e["pin_position"].is_null() ? 0 : 1;
          for (size_t k = 0; k < stage.repushes.size(); ++k) {
            std::string key = "head_repush_mm_max_" + std::to_string(k);
            context = key;
            localbad = 0;
            check(stage.repushes[k].max_mm, e["diagnostics"][key]);
            expected_updates += e["diagnostics"][key].get<double>() >= 1;
          }
          if (updates != expected_updates)
            throw std::runtime_error("relation target update schedule");
        }
        if (calls != e["calls"].size())
          throw std::runtime_error("missing relation solve");
        ck("relation delta", stage.delta, e["delta"]);
        if (bool(pin) != !e["pin_position"].is_null())
          throw std::runtime_error("relation pin presence");
        if (pin) {
          for (size_t t = 0; t < pin->centers.size(); ++t) {
            Matrix one(1, 3);
            one.row(0) = pin->centers[t];
            ck("relation pin center", one, e["pin_position"][t]);
            ck("relation pin rotation", pin->torso[t].block<3, 3>(0, 0), e["pin_rotation"][t][0]);
          }
        }
      }
    }
    std::cout << total << " values, " << bad << " mismatch\n";
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
