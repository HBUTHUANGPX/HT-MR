#include "hoi_metrics.hpp"
#include "emr/dexterous/geometry_accelerators.hpp"
#include "emr/dexterous/hand_mirror.hpp"
#include "emr/dexterous/interaction_mesh.hpp"
#include "emr/dexterous/object_parts.hpp"
#include "emr/hoi/robot_composition.hpp"
#include "hoi_reports.hpp"
#include "umr/kdtree.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <regex>
#include <set>
#include <stdexcept>

namespace htmr::emr::eval::hoi_eval {
namespace {
using V3 = Eigen::Vector3d;
using R3 = Eigen::Matrix3d;
using Values = std::vector<double>;
using Mask = std::vector<unsigned char>;
constexpr double raddeg = 180. / 3.14159265358979323846;
const std::array<std::string, 2> sides{"right", "left"};
std::string tag(const Json &x) { return x.dump(); }
double mean(const Values &v) {
  return v.empty() ? NAN : std::accumulate(v.begin(), v.end(), 0.) / v.size();
}
double maximum(const Values &v) {
  return v.empty() ? NAN : *std::max_element(v.begin(), v.end());
}
double percentile(Values v, double p) {
  if (v.empty())
    return NAN;
  std::sort(v.begin(), v.end());
  double i = (v.size() - 1) * p / 100.;
  size_t a = static_cast<size_t>(i), b = std::min(a + 1, v.size() - 1);
  return v[a] + (i - a) * (v[b] - v[a]);
}
Json number(double x) { return std::isfinite(x) ? Json(x) : Json(nullptr); }
Json pct(const Mask &m) {
  return m.empty() ? Json(nullptr)
                   : Json(100. * std::count(m.begin(), m.end(), 1) / m.size());
}
int count(const Mask &m) { return std::count(m.begin(), m.end(), 1); }
Values select(const Values &v, const Mask &m) {
  Values out;
  for (size_t t = 0; t < v.size(); ++t)
    if (m[t])
      out.push_back(v[t]);
  return out;
}
Mask cmp(const Values &v, double x, bool greater = false) {
  Mask m;
  for (double a : v)
    m.push_back(greater ? a > x : a < x);
  return m;
}
Values values(const Eigen::VectorXd &x) {
  return Values(x.data(), x.data() + x.size());
}
V3 pos(const Pose &p) { return p.block<3, 1>(0, 3); }
R3 rot(const Pose &p) { return p.block<3, 3>(0, 0); }
V3 world(const Pose &p, const V3 &x) { return rot(p) * x + pos(p); }
V3 local(const Pose &p, const V3 &x) {
  return rot(p).transpose() * (x - pos(p));
}
Matrix local_points(const Pose &p, const HandPoints &x, double scale = 1.) {
  Matrix m(x.size(), 3);
  for (size_t i = 0; i < x.size(); ++i)
    m.row(i) = (local(p, x[i]) / scale).transpose();
  return m;
}
double angle(const V3 &a, const V3 &b) {
  return std::acos(std::clamp(
             a.dot(b) / (std::max(a.norm(), 1e-12) * std::max(b.norm(), 1e-12)),
             -1., 1.)) *
         raddeg;
}
double angle(const R3 &a, const R3 &b) {
  return std::acos(
             std::clamp(((a.transpose() * b).trace() - 1) * .5, -1., 1.)) *
         raddeg;
}
R3 heading(const R3 &r, int col) {
  V3 x = r.col(col);
  x.z() = 0;
  x /= std::max(x.norm(), 1e-9);
  R3 h;
  h.col(0) = x;
  h.col(1) = V3(-x.y(), x.x(), 0);
  h.col(2) = V3::UnitZ();
  return h;
}
R3 exp(const V3 &v) {
  return v.norm() > 0
             ? Eigen::AngleAxisd(v.norm(), v.normalized()).toRotationMatrix()
             : R3::Identity();
}
V3 log(const R3 &r) {
  Eigen::AngleAxisd a(r);
  return a.angle() * a.axis();
}
Pose pose_from_q(const Matrix &q, int t) {
  Pose p = Pose::Identity();
  p.block<3, 3>(0, 0) = exp(q.block<1, 3>(t, 3).transpose());
  p.block<3, 1>(0, 3) = q.block<1, 3>(t, 0).transpose();
  return p;
}
Pose mirror(const Pose &p, const R3 &hm) {
  R3 x = R3::Identity();
  x(0, 0) = -1;
  Pose o = Pose::Identity();
  o.block<3, 3>(0, 0) = x * rot(p) * hm;
  o.block<3, 1>(0, 3) = x * pos(p);
  return o;
}
V3 human(const HumanMotion &b, int t, const std::string &n) {
  return b.positions.at(t * b.joint_names.size() + b.index(n));
}
R3 human_rot(const HumanMotion &b, int t, const std::string &n) {
  return b.rotations.at(t * b.joint_names.size() + b.index(n));
}
int joint(const std::vector<std::string> &ns, const std::string &n) {
  auto i = std::find(ns.begin(), ns.end(), n);
  if (i == ns.end())
    throw std::invalid_argument("HOI result lacks joint: " + n);
  return i - ns.begin();
}
Values json_values(const Json &j) {
  Values v;
  for (const auto &x : j)
    v.push_back(x.is_number() ? x.get<double>() : NAN);
  return v;
}
void aggregate(Json &o, const std::string &key) {
  Values v;
  for (const auto &s : sides) {
    auto i = o.find(s + "_" + key);
    if (i != o.end() && i->is_number() && std::isfinite(i->get<double>()))
      v.push_back(i->get<double>());
  }
  o["hands_" + key] = number(mean(v));
}
struct Masks {
  std::array<Mask, 2> contact, free, near;
};
struct Scene {
  std::vector<HandObjectBody> parts;
  std::vector<std::string> names;
  std::vector<std::vector<Pose>> robot, human;
  std::vector<ObjectSDF> sdfs;
  std::array<std::vector<ObjectSDF>, 2> hand_sdfs;
  std::array<double, 2> pocket{};
  bool open = false, hand_free = false;
  std::optional<std::vector<Pose>> table;
  V3 center = V3::Zero(), half = V3::Zero();
  double top = 0;
};
Scene scene(const hoi::HoiResult &r, const HoiMetricInput &in, const Json &th) {
  Scene s;
  s.parts = in.parts;
  s.names = in.part_names;
  const auto &clip = in.input;
  if (s.parts.empty()) {
    HandObjectBody b;
    b.mesh.vertices = clip.object_mesh.vertices;
    b.mesh.faces = clip.object_mesh.faces;
    b.poses = clip.object.object_poses;
    s.parts.push_back(std::move(b));
  }
  if (s.names.empty()) {
    if (s.parts.size() != 1)
      throw std::invalid_argument("HOI articulated input requires part_names");
    s.names = {"object"};
  }
  if (s.names.size() != s.parts.size())
    throw std::invalid_argument("HOI part_names size mismatch");
  const int T = r.frames.size(), P = s.parts.size();
  s.robot.resize(T);
  s.human.resize(T);
  for (int t = 0; t < T; ++t)
    for (int j = 0; j < P; ++j) {
      const Pose hp = s.parts[j].poses.empty()
                          ? Pose(Pose::Identity())
                          : s.parts[j].poses.at(r.frames[t]);
      s.human[t].push_back(hp);
      if (r.part_names.size() == s.parts.size()) {
        if (r.part_names != s.names)
          throw std::invalid_argument(
              "HOI result part order differs from normalized input");
        s.robot[t].push_back(r.part_poses.at(j).at(t));
      } else
        s.robot[t].push_back(
            r.object_poses.at(t) *
            clip.object.object_poses.at(r.frames[t]).inverse() * hp);
    }
  const Json meta = from_value(clip.meta);
  s.open = meta.value("object_open_cavity", false);
  s.hand_free = s.open && th.value("open_cavity_depth",
                                   std::string("filled")) == "hand_free";
  for (int j = 0; j < P; ++j) {
    s.sdfs.push_back(
        ObjectSDF::build(s.parts[j].mesh, s.open, s.names[j], in.cache_root));
    if (s.hand_free)
      for (int k = 0; k < 2; ++k) {
        HandPoints pocket;
        for (size_t t = 0; t < clip.hands[k].vertices.size(); ++t)
          for (const auto &v : clip.hands[k].vertices[t])
            pocket.push_back(local(s.parts[j].poses.empty()
                                       ? Pose(Pose::Identity())
                                       : s.parts[j].poses.at(t),
                                   v));
        s.hand_sdfs[k].push_back(ObjectSDF::build(
            s.parts[j].mesh, true, s.names[j] + "_" + sides[k], in.cache_root,
            pocket, th.value("open_cavity_seed_mm", 6.) * .001,
            th.value("open_cavity_radius_mm", 10.) * .001));
        s.pocket[k] += s.hand_sdfs[k].back().info.value("pocket_cm3", 0.);
      }
  }
  if (r.table_poses && clip.table_mesh && !clip.table_mesh->vertices.empty()) {
    s.table = r.table_poses;
    s.top = -INFINITY;
    V3 lo = V3::Constant(INFINITY), hi = V3::Constant(-INFINITY);
    for (const auto &v : clip.table_mesh->vertices) {
      V3 x = r.table_scale * v;
      lo = lo.cwiseMin(x);
      hi = hi.cwiseMax(x);
      s.top = std::max(s.top, world(s.table->at(0), x).z());
    }
    s.center = .5 * (lo + hi);
    s.half = .5 * (hi - lo);
    Eigen::Index k;
    s.half.minCoeff(&k);
    double z = (*s.table)[0](2, k), down = z > 0 ? -1. : z < 0 ? 1. : -1.;
    s.center[k] += down * .5 * th.at("table_slab_m").get<double>();
    s.half[k] += .5 * th.at("table_slab_m").get<double>();
  }
  return s;
}
Masks contact(Json &out, const hoi::HoiResult &r, const HoiMetricInput &in,
              const Scene &s, const FrameGeometry &g, const Json &th) {
  const int T = r.frames.size(), P = s.parts.size();
  Masks m;
  std::array<Values, 2> d, hd;
  std::map<std::string, Mask> pooled;
  Mask false_c, near_w, far_fc;
  Values nw, ff, nd, within;
  for (int k = 0; k < 2; ++k) {
    const std::string pre = sides[k] + "_";
    d[k].resize(T);
    hd[k].assign(T, INFINITY);
    m.contact[k].resize(T);
    m.free[k].resize(T);
    m.near[k].resize(T);
    const auto labels = anchor_contact_frames(in.dexterous[k]->grading_anchors);
    const auto free =
        free_contact_frames(labels, th.at("free_margin_frames").get<int>());
    for (int t = 0; t < T; ++t) {
      int f = r.frames[t];
      m.contact[k][t] = labels.at(f) != 0;
      m.free[k][t] = free.at(f);
      d[k][t] = g.hand_min_filled[k].row(t).minCoeff();
      for (int j = 0; j < P; ++j) {
        auto x = s.sdfs[j](
            local_points(s.human[t][j], in.input.hands[k].vertices.at(f)));
        if (x.size())
          hd[k][t] = std::min(hd[k][t], x.minCoeff());
      }
    }
    out[pre + "contact_frames"] = count(m.contact[k]);
    out[pre + "free_frames"] = count(m.free[k]);
    for (const auto &mm : th.at("within_mm")) {
      auto w = cmp(select(d[k], m.contact[k]), mm.get<double>() * .001);
      out[pre + "within" + tag(mm)] = pct(w);
      auto &dst = pooled[tag(mm)];
      dst.insert(dst.end(), w.begin(), w.end());
    }
    Mask fc = cmp(select(d[k], m.free[k]),
                  th.at("false_contact_mm").get<double>() * .001);
    out[pre + "false_contact"] = pct(fc);
    false_c.insert(false_c.end(), fc.begin(), fc.end());
    if (P > 1)
      for (int j = 0; j < P; ++j) {
        out[pre + "part_" + s.names[j] + "_obj_max"] =
            1000 * std::max(0., -g.hand_min[k].col(j).minCoeff());
        Values gaps;
        for (int t = 0; t < T; ++t)
          if (m.contact[k][t])
            gaps.push_back(std::max(0., g.hand_min[k](t, j)) * 1000);
        out[pre + "part_" + s.names[j] + "_gap_contact_median"] =
            number(percentile(gaps, 50));
      }
    m.near[k] = cmp(hd[k], th.value("near_mm", 10.) * .001);
    Mask far = cmp(hd[k], th.value("far_mm", 30.) * .001, true);
    int noanchor = 0;
    for (int t = 0; t < T; ++t)
      noanchor += m.near[k][t] && !m.contact[k][t];
    out[pre + "near_frames"] = count(m.near[k]);
    out[pre + "near_no_anchor_frames"] = noanchor;
    auto w = cmp(select(d[k], m.near[k]), th.value("near_mm", 10.) * .001);
    out[pre + "near_within10"] = pct(w);
    near_w.insert(near_w.end(), w.begin(), w.end());
    if (!w.empty())
      nw.push_back(out[pre + "near_within10"]);
    auto f =
        cmp(select(d[k], far), th.value("far_false_contact_mm", 5.) * .001);
    out[pre + "far_frames"] = count(far);
    out[pre + "far_false_contact_frames"] = count(f);
    out[pre + "far_false_contact"] = pct(f);
    far_fc.insert(far_fc.end(), f.begin(), f.end());
    if (count(far) >= th.value("far_false_contact_min_frames", 20) &&
        !f.empty())
      ff.push_back(out[pre + "far_false_contact"]);
    Json breaks = Json::array();
    int longest = 0;
    for (int a = 0; a < T;) {
      if (!(m.near[k][a] && d[k][a] > th.value("hover_mm", 30.) * .001)) {
        ++a;
        continue;
      }
      int b = a + 1;
      while (b < T && m.near[k][b] &&
             d[k][b] > th.value("hover_mm", 30.) * .001)
        ++b;
      longest = std::max(longest, b - a);
      if (b - a > th.value("hover_run_frames", 5))
        for (int t = a; t < b; ++t)
          breaks.push_back(t);
      a = b;
    }
    out[pre + "near_hover_run_max"] = longest;
    out[pre + "hover_break_list"] = breaks;
    int worst = -1;
    for (int t = 0; t < T; ++t)
      if (m.near[k][t] && (worst < 0 || d[k][t] > d[k][worst]))
        worst = t;
    out[pre + "near_dist_max"] =
        worst < 0 ? Json(nullptr) : number(1000 * d[k][worst]);
    out[pre + "near_dist_worst_frame"] =
        worst < 0 ? Json(nullptr) : Json(worst);
    if (worst >= 0)
      nd.push_back(1000 * d[k][worst]);
    if (count(m.contact[k]) && out.contains(pre + "within10"))
      within.push_back(out[pre + "within10"]);
  }
  for (auto key : {"near_frames", "near_no_anchor_frames", "far_frames",
                   "far_false_contact_frames", "contact_frames", "free_frames"})
    out[std::string("hands_") + key] =
        out[std::string("right_") + key].get<int>() +
        out[std::string("left_") + key].get<int>();
  out["hands_near_within10"] = pct(near_w);
  out["hands_far_false_contact"] = pct(far_fc);
  out["hands_false_contact"] = pct(false_c);
  out["hands_near_hover_run_max"] =
      std::max(out["right_near_hover_run_max"].get<int>(),
               out["left_near_hover_run_max"].get<int>());
  out["hands_near_dist_max"] = number(maximum(nd));
  out["gate_near_within10_min"] =
      nw.empty() ? Json(nullptr)
                 : number(*std::min_element(nw.begin(), nw.end()));
  out["gate_far_false_contact_max"] = number(maximum(ff));
  out["gate_within10_min"] =
      within.empty() ? Json(nullptr)
                     : number(*std::min_element(within.begin(), within.end()));
  for (auto &[mm, w] : pooled)
    out["hands_within" + mm] = pct(w);
  Mask sync;
  for (int t = 0; t < T; ++t)
    if (m.contact[0][t] && m.contact[1][t])
      sync.push_back(d[0][t] < th.at("bimanual_sync_mm").get<double>() * .001 &&
                     d[1][t] < th.at("bimanual_sync_mm").get<double>() * .001);
  out["bimanual_frames"] = sync.size();
  out["bimanual_sync"] = pct(sync);
  out["open_cavity_depth"] = s.hand_free ? "hand_free"
                             : s.open    ? "filled"
                                         : "mesh";
  for (int k = 0; k < 2; ++k)
    out[sides[k] + "_pocket_cm3"] =
        s.hand_free ? Json(s.pocket[k]) : Json(nullptr);
  for (const std::string suffix : {"", "_filled"}) {
    const auto &hm = suffix.empty() ? g.hand_min : g.hand_min_filled;
    Values mx(T, 0);
    const auto mid = th.at("hand_pen_frames_mm")[1];
    for (int k = 0; k < 2; ++k) {
      Values hp(T);
      Json frames = Json::array();
      for (int t = 0; t < T; ++t) {
        hp[t] = 1000 * std::max(0., -hm[k].row(t).minCoeff());
        mx[t] = std::max(mx[t], hp[t]);
        if (hp[t] > mid.get<double>())
          frames.push_back(t);
      }
      const auto pre = sides[k] + "_hand_obj_";
      out[pre + "max" + suffix] = maximum(hp);
      out[pre + "p99" + suffix] = percentile(hp, 99);
      out[pre + "frames_gt" + tag(mid) + suffix] = frames.size();
      out[pre + "gt" + tag(mid) + "_list" + suffix] = frames;
      out[pre + "worst_frame" + suffix] =
          std::max_element(hp.begin(), hp.end()) - hp.begin();
    }
    out["hands_obj_max" + suffix] = maximum(mx);
    out["hands_obj_max_median" + suffix] = percentile(mx, 50);
    out["hands_obj_p99" + suffix] = percentile(mx, 99);
    out["hands_obj_frames_gt5" + suffix] =
        count(cmp(mx, mid.get<double>(), true));
    for (const auto &mm : th.at("hand_pen_frames_mm"))
      out["hands_obj_pct_gt" + tag(mm) + suffix] =
          pct(cmp(mx, mm.get<double>(), true));
    if (suffix.empty()) {
      auto cl = th.value("hand_obj_class_mm", Json::array({4, 5, 7}));
      double x = maximum(mx);
      std::string c = x <= cl[0].get<double>()   ? "margin"
                      : x <= cl[1].get<double>() ? "marginal_pass"
                      : count(cmp(mx, cl[1].get<double>(), true)) <=
                                  th.value("hand_obj_marginal_frames", 3) &&
                              x <= cl[2].get<double>()
                          ? "marginal_fail"
                          : "fail";
      out["hand_obj_class"] = c;
      for (auto v : {"margin", "marginal_pass", "marginal_fail", "fail"})
        out[std::string("hand_obj_class_") + v] = int(c == v);
    }
  }
  for (int k = 0; k < 2; ++k)
    out[sides[k] + "_hand_table_max"] = 1000 * g.hand_tab.col(k).maxCoeff();
  return m;
}
double human_scale(const HoiMetricInput &in, RobotContext &ctx) {
  const auto &b = in.input.body;
  double h = 0;
  for (auto sd : {"left", "right"}) {
    auto p = [&](const char *n) {
      return b.rest_positions.at(b.index(std::string(sd) + "_" + n));
    };
    h += (p("knee") - p("hip")).norm() + (p("ankle") - p("knee")).norm();
  }
  h *= .5;
  if (!(h > 0))
    throw std::invalid_argument("HOI human rest leg length is zero");
  if (!ctx.extra.contains("robot_leg")) {
    auto kp = ctx.mj->zero_pose_keypoints();
    double l = 0;
    for (auto sd : {"l", "r"})
      l +=
          (kp.at(std::string(sd) + "_knee") - kp.at(std::string(sd) + "_hip"))
              .norm() +
          (kp.at(std::string(sd) + "_ankle") - kp.at(std::string(sd) + "_knee"))
              .norm();
    ctx.extra["robot_leg"] = .5 * l;
  }
  return ctx.extra["robot_leg"].get<double>() / h;
}
double acceleration(const std::vector<V3> &p, double fps) {
  Values a;
  for (size_t t = 2; t < p.size(); ++t)
    a.push_back(((p[t] - 2 * p[t - 1] + p[t - 2]) * fps * fps).squaredNorm());
  return std::sqrt(mean(a));
}
double angular_acceleration(const std::vector<R3> &r, double fps) {
  std::vector<V3> w;
  for (size_t t = 1; t < r.size(); ++t)
    w.push_back(log(r[t] * r[t - 1].transpose()) * fps);
  Values a;
  for (size_t t = 1; t < w.size(); ++t)
    a.push_back(((w[t] - w[t - 1]) * fps).squaredNorm());
  return std::sqrt(mean(a));
}
void body_object(Json &o, const hoi::HoiResult &r, const HoiMetricInput &in,
                 RobotContext &ctx, const Scene &s, const FrameGeometry &g,
                 const Matrix &q, const Json &th, double scale) {
  const int T = r.frames.size();
  const double fps = r.fps ? r.fps : 30.;
  const auto &b = in.input.body;
  const auto &names = ctx.mj->joint_names;
  auto n_gt = [](const Eigen::VectorXd &v, double x) {
    return (v.array() > x).count();
  };
  o["body_obj_max"] = 1000 * g.body_obj.maxCoeff();
  o["body_obj_frames_gt5"] =
      n_gt(g.body_obj, th.at("body_pen_mm").get<double>() * .001);
  o["table_max"] =
      1000 * std::max(g.body_tab.maxCoeff(), g.hand_tab.maxCoeff());
  o["body_table_max"] = 1000 * g.body_tab.maxCoeff();
  o["floor_max"] = 1000 * g.floor.maxCoeff();
  o["floor_frames_gt10"] =
      n_gt(g.floor, th.at("floor_mm")[0].get<double>() * .001);
  o["floor_frames_gt2"] =
      n_gt(g.floor, th.at("floor_mm")[1].get<double>() * .001);
  o["self_body_max"] = 1000 * g.pen_cls.at("body").maxCoeff();
  o["self_body_frames_gt1"] =
      n_gt(g.pen_cls.at("body"), th.at("self_mm").get<double>() * .001);
  o["hand_body_max"] = 1000 * g.pen_cls.at("hand_body").maxCoeff();
  o["hand_hand_max"] = 1000 * g.pen_cls.at("hand_hand").maxCoeff();
  o["self_max"] = std::max(o["self_body_max"].get<double>(),
                           o["hand_body_max"].get<double>());
  o["head_pen_max"] = 1000 * g.head_pen.maxCoeff();
  std::vector<std::pair<std::string, int>> pairs(g.self_pairs.begin(),
                                                 g.self_pairs.end());
  std::stable_sort(
      pairs.begin(), pairs.end(),
      [](const auto &a, const auto &b) { return a.second > b.second; });
  o["self_pairs"] = Json::object();
  for (size_t i = 0; i < std::min<size_t>(8, pairs.size()); ++i)
    o["self_pairs"][pairs[i].first] = pairs[i].second;
  std::vector<V3> ho, ro;
  std::vector<R3> hr, rr, Hh, Hr;
  Values dh, dr, up, place, place_rot, bodyerr, art;
  Mask phase, near;
  V3 gh = human(b, r.frames[0], "pelvis");
  gh.z() = 0;
  V3 gr = q.block<1, 3>(0, 0).transpose();
  gr.z() = 0;
  for (int t = 0; t < T; ++t) {
    int f = r.frames[t];
    ho.push_back(pos(in.input.object.object_poses.at(f)));
    ro.push_back(pos(r.object_poses[t]));
    hr.push_back(rot(in.input.object.object_poses[f]));
    rr.push_back(rot(r.object_poses[t]));
    dh.push_back((ho.back() - human(b, f, "head")).norm());
    dr.push_back((ro.back() - g.head.row(t).transpose()).norm());
    phase.push_back(dh.back() < th.at("head_phase_m").get<double>());
    near.push_back(dh.back() < th.value("head_near_m", .2));
    up.push_back(
        angle(V3(g.torso_R[t].col(2)), V3(human_rot(b, f, "head").col(1))));
    place.push_back(1000 *
                    (ro.back() - (scale * (ho.back() - gh) + gr)).norm());
    place_rot.push_back(angle(rr.back(), hr.back()));
    Hr.push_back(heading(g.pelvis_R[t], 0));
    Hh.push_back(heading(human_rot(b, f, "pelvis"), 2));
    bodyerr.push_back(
        1000 * (Hr.back().transpose() *
                    (ro.back() - q.block<1, 3>(t, 0).transpose()) / scale -
                Hh.back().transpose() * (ho.back() - human(b, f, "pelvis")))
                   .norm());
    if (s.parts.size() > 1)
      art.push_back(
          angle(R3(rot(s.robot[t][0]).transpose() * rot(s.robot[t][1])),
                R3(rot(s.human[t][0]).transpose() * rot(s.human[t][1]))));
  }
  o["head_phase_frames"] = count(phase);
  if (count(phase) && ctx.head_geom >= 0) {
    o["head_dist_robot"] = 1000 * percentile(select(dr, phase), 50);
    o["head_dist_human"] = 1000 * percentile(select(dh, phase), 50);
    o["head_dist_human_scaled"] = scale * o["head_dist_human"].get<double>();
    o["head_up_err"] = percentile(select(up, phase), 50);
  }
  o["head_near_frames"] = count(near);
  for (auto key :
       {"head_near_absdiff_median", "head_near_absdiff_max",
        "head_near_absdiff_human_median", "head_near_absdiff_human_max",
        "head_clearance_robot_median", "head_clearance_robot_min"})
    o[key] = nullptr;
  if (count(near) && ctx.head_geom >= 0) {
    for (const std::string suffix : {"", "_human"}) {
      Values diff;
      for (int t = 0; t < T; ++t)
        if (near[t])
          diff.push_back(
              1000 * std::abs(dr[t] - (suffix.empty() ? scale : 1.) * dh[t]));
      o["head_near_absdiff" + suffix + "_median"] = percentile(diff, 50);
      o["head_near_absdiff" + suffix + "_max"] = maximum(diff);
    }
    if (g.head_min.allFinite()) {
      auto v = select(values(g.head_min), near);
      o["head_clearance_robot_median"] = 1000 * percentile(v, 50);
      o["head_clearance_robot_min"] =
          1000 * *std::min_element(v.begin(), v.end());
    }
  }
  o["obj_place_pos_mean"] = mean(place);
  o["obj_place_pos_max"] = maximum(place);
  o["obj_place_rot_mean"] = mean(place_rot);
  o["obj_body_frame_err"] = mean(bodyerr);
  o["articulation_err_max"] = art.empty() ? 0 : maximum(art);
  if (T > 2) {
    double ha = scale * acceleration(ho, fps),
           hw = angular_acceleration(hr, fps);
    o["obj_lin_acc_ratio"] =
        ha > 1e-9 ? number(acceleration(ro, fps) / ha) : Json(nullptr);
    o["obj_ang_acc_ratio"] =
        hw > 1e-9 ? number(angular_acceleration(rr, fps) / hw) : Json(nullptr);
    int rest = 0, moved = 0;
    for (int t = 1; t < T; ++t)
      if ((ho[t] - ho[t - 1]).norm() * fps <
          th.at("object_rest").at("speed_mps").get<double>()) {
        ++rest;
        moved += (ro[t] - ro[t - 1]).norm() * 1000 >
                 th.at("object_rest").at("move_mm").get<double>();
      }
    o["obj_rest_frames"] = rest;
    o["obj_rest_moved_frames"] = moved;
  }
  double support_violation = 0;
  for (int t = 0; t < T; ++t) {
    V3 lowest = V3::Constant(INFINITY);
    for (size_t j = 0; j < s.parts.size(); ++j)
      for (const auto &v : s.parts[j].mesh.vertices) {
        V3 x = world(s.robot[t][j], r.object_scale * v);
        if (x.z() < lowest.z())
          lowest = x;
      }
    double support = 0;
    if (s.table) {
      V3 lt = local(s.table->at(t), lowest) - s.center;
      Eigen::Index axis;
      s.half.minCoeff(&axis);
      bool over = true;
      for (int j = 0; j < 3; ++j)
        if (j != axis && std::abs(lt[j]) > s.half[j])
          over = false;
      if (over &&
          lowest.z() >= s.top - .5 * th.at("table_slab_m").get<double>())
        support = s.top;
    }
    support_violation = std::max(support_violation, support - lowest.z());
  }
  o["obj_support_violation"] = 1000 * support_violation;
  const std::array<std::array<std::string, 5>, 4> segments{
      {{{"upper_arm", "shoulder", "elbow", "shoulder_roll_link", "elbow_link"}},
       {{"forearm", "elbow", "wrist", "elbow_link", "wrist_roll_link"}},
       {{"thigh", "hip", "knee", "hip_roll_link", "knee_link"}},
       {{"shank", "knee", "ankle", "knee_link", "ankle_roll_link"}}}};
  Values limb;
  for (const auto &sg : segments) {
    Values e;
    for (int k = 0; k < 2; ++k)
      for (int t = 0; t < T; ++t) {
        std::string sd = k == 0 ? "left" : "right";
        e.push_back(
            angle(V3(g.links.at(sg[4])[k].row(t) - g.links.at(sg[3])[k].row(t)),
                  V3(human(b, r.frames[t], sd + "_" + sg[2]) -
                     human(b, r.frames[t], sd + "_" + sg[1]))));
      }
    o["dir_" + sg[0]] = percentile(e, 50);
    limb.push_back(percentile(e, 50));
  }
  Values torso, feet, pz, hpz, pheight, knee, hknee, kdiff, slide, ffloat;
  int stance_count = 0;
  std::array<double, 2> foot_min{INFINITY, INFINITY};
  for (int k = 0; k < 2; ++k)
    for (int t = 0; t < T; ++t)
      foot_min[k] = std::min(
          foot_min[k],
          human(b, r.frames[t], k == 0 ? "left_foot" : "right_foot").z());
  for (int t = 0; t < T; ++t) {
    int f = r.frames[t];
    torso.push_back(
        angle(V3(g.torso_R[t].col(2)), V3(human_rot(b, f, "spine3").col(1))));
    pz.push_back(q(t, 2));
    hpz.push_back(human(b, f, "pelvis").z());
    pheight.push_back(std::abs(pz.back() - scale * hpz.back()));
    V3 hipr = .5 * (g.links.at("hip_roll_link")[0].row(t) +
                    g.links.at("hip_roll_link")[1].row(t))
                       .transpose(),
       hiph = .5 * (human(b, f, "left_hip") + human(b, f, "right_hip"));
    for (int k = 0; k < 2; ++k) {
      std::string sd = k == 0 ? "left" : "right";
      V3 ankle = g.links.at("ankle_roll_link")[k].row(t).transpose();
      feet.push_back(
          (Hr[t].transpose() * (ankle - hipr) -
           scale * Hh[t].transpose() * (human(b, f, sd + "_ankle") - hiph))
              .norm());
      double kn = q(t, 7 + joint(names, sd + "_knee_joint")) * raddeg,
             hn = angle(
                 V3(human(b, f, sd + "_knee") - human(b, f, sd + "_hip")),
                 V3(human(b, f, sd + "_ankle") - human(b, f, sd + "_knee")));
      knee.push_back(kn);
      hknee.push_back(hn);
      kdiff.push_back(kn - hn);
      if (t > 0) {
        V3 hf = human(b, f, sd + "_foot"),
           prev = human(b, r.frames[t - 1], sd + "_foot");
        if (hf.z() <
                foot_min[k] + th.at("stance").at("height_m").get<double>() &&
            (hf - prev).head<2>().norm() * fps <
                th.at("stance").at("speed_mps").get<double>()) {
          ++stance_count;
          slide.push_back(
              (ankle - g.links.at("ankle_roll_link")[k].row(t - 1).transpose())
                  .head<2>()
                  .norm() *
              fps);
          ffloat.push_back(std::max(0., g.foot_low(t, k)));
        }
      }
    }
  }
  o["dir_torso"] = percentile(torso, 50);
  limb.push_back(percentile(torso, 50));
  o["dir_limb_mean"] = mean(limb);
  o["feet_pos_err"] = 100 * mean(feet);
  o["pelvis_z"] = 1000 * percentile(pz, 50);
  o["human_pelvis_z"] = 1000 * percentile(hpz, 50);
  o["pelvis_height_err"] = 1000 * mean(pheight);
  o["knee"] = percentile(knee, 50);
  o["human_knee"] = percentile(hknee, 50);
  o["knee_minus_human"] = mean(kdiff);
  if (T > 1) {
    o["foot_slide_speed"] = number(100 * mean(slide));
    o["foot_float"] = number(100 * mean(ffloat));
    o["human_stance_frac"] = double(stance_count) / (2 * (T - 1));
  }
  int limit_frames = 0, vel_frames = 0, jumps = 0;
  double worst = 0;
  for (int t = 0; t < T; ++t) {
    bool lv = false, vv = false, jump = false;
    for (size_t j = 0; j < names.size(); ++j) {
      double v = std::max(ctx.mj->limits(j, 0) - q(t, 7 + j),
                          q(t, 7 + j) - ctx.mj->limits(j, 1));
      worst = std::max(worst, v);
      lv |= v > th.at("joint_limit_rad").get<double>();
      if (t) {
        double step = std::abs(q(t, 7 + j) - q(t - 1, 7 + j));
        vv |= step > ctx.mj->vel_limits[j] / fps;
        jump |= step > th.at("jump_rad").get<double>();
      }
    }
    limit_frames += lv;
    vel_frames += vv;
    jumps += jump;
  }
  o["limit_viol_frames"] = limit_frames;
  o["limit_viol_max_deg"] = worst * raddeg;
  if (T > 1) {
    o["vel_limit_frames"] = vel_frames;
    o["jump_frames"] = jumps;
  }
  if (T > 3) {
    std::set<std::string> hand_names;
    for (const auto &ns : ctx.composition.hand_joints)
      hand_names.insert(ns.begin(), ns.end());
    Values acc, jerk, pacc;
    int arm_steps = 0;
    for (int t = 1; t < T; ++t) {
      bool arm_step = false;
      for (size_t j = 0; j < names.size(); ++j)
        if (!hand_names.count(names[j])) {
          const int c = 7 + j;
          if (t >= 2)
            acc.push_back((q(t, c) - 2 * q(t - 1, c) + q(t - 2, c)) * fps *
                          fps);
          if (t >= 3)
            jerk.push_back(
                (q(t, c) - 3 * q(t - 1, c) + 3 * q(t - 2, c) - q(t - 3, c)) *
                fps * fps * fps);
          if (names[j].find("shoulder") != std::string::npos ||
              names[j].find("elbow") != std::string::npos ||
              names[j].find("wrist") != std::string::npos)
            arm_step |= std::abs(q(t, c) - q(t - 1, c)) >
                        th.at("arm_step_deg").get<double>() / raddeg;
        }
      arm_steps += arm_step;
      if (t >= 2)
        for (int j = 0; j < 3; ++j)
          pacc.push_back((q(t, j) - 2 * q(t - 1, j) + q(t - 2, j)) * fps * fps);
    }
    auto rms = [](const Values &x) {
      double sum = 0;
      for (double v : x)
        sum += v * v;
      return x.empty() ? NAN : std::sqrt(sum / x.size());
    };
    o["acc_rms"] = number(rms(acc));
    for (double &v : acc)
      v = std::abs(v);
    o["acc_p99"] = number(percentile(acc, 99));
    o["jerk_rms"] = number(rms(jerk));
    o["pelvis_acc_rms"] = number(rms(pacc));
    o["arm_steps_gt10"] = arm_steps;
    for (int k = 0; k < 2; ++k) {
      Values fa;
      for (const auto &n : ctx.composition.hand_joints[k]) {
        int j = 7 + joint(r.joint_names, n);
        for (int t = 2; t < r.q.rows(); ++t)
          fa.push_back((r.q(t, j) - 2 * r.q(t - 1, j) + r.q(t - 2, j)) * fps *
                       fps);
      }
      std::vector<R3> pr;
      for (const auto &p : g.palm[k])
        pr.push_back(rot(p));
      o[sides[k] + "_finger_acc_rms"] = number(rms(fa));
      o[sides[k] + "_wrist_ang_acc"] = number(angular_acceleration(pr, fps));
    }
    aggregate(o, "finger_acc_rms");
    aggregate(o, "wrist_ang_acc");
  }
}
struct HandFrames {
  std::vector<std::map<std::string, Pose>> poses;
  std::vector<HandPoints> surface;
  std::vector<HandKeypoints> keypoints;
};
HandFrames hand_frames(const HandMetricsModel &model, const Matrix &q,
                       bool keypoints) {
  const auto &geo = model.geometry.solver;
  HandFrames out;
  std::optional<InteractionKeypointMap> km;
  if (keypoints) {
    try {
      km = InteractionKeypointMap::for_robot(model.geometry.spec.name);
    } catch (const std::invalid_argument &) {
    }
  }
  for (int t = 0; t < q.rows(); ++t) {
    std::map<std::string, Pose> p;
    p[model.robot.root_link()] = Pose::Identity();
    std::set<std::string> done;
    while (done.size() < model.robot.joints().size()) {
      bool progress = false;
      for (const auto &j : model.robot.joints())
        if (!done.count(j.name) && p.count(j.parent)) {
          Pose motion = Pose::Identity();
          double a = j.type == RobotJoint::Fixed
                         ? 0.
                         : q(t, 6 + j.actuator) * j.multiplier + j.offset;
          if (j.type == RobotJoint::Revolute)
            motion.block<3, 3>(0, 0) = exp(j.axis * a);
          if (j.type == RobotJoint::Prismatic)
            motion.block<3, 1>(0, 3) = j.axis * a;
          p[j.child] = p.at(j.parent) * j.origin * motion;
          done.insert(j.name);
          progress = true;
        }
      if (!progress)
        throw std::invalid_argument("HOI hand joint tree is disconnected");
    }
    Pose base = pose_from_q(q, t);
    for (auto &[name, P] : p)
      P = base * P;
    HandPoints S;
    for (const auto &sample : geo.surface)
      S.push_back(world(p.at(geo.link_names.at(sample.link)), sample.point));
    out.surface.push_back(std::move(S));
    if (km) {
      HandKeypoints kp;
      for (int i = 0; i < 21; ++i)
        kp[i] = pos(p.at(km->links[i]));
      out.keypoints.push_back(kp);
    }
    out.poses.push_back(std::move(p));
  }
  return out;
}
int finger(const std::string &n) {
  std::smatch match;
  static const std::regex pattern("Link_([1-5])[0-9][RL]");
  if (std::regex_match(n, match, pattern))
    return std::stoi(match[1]);
  int k = 1;
  for (auto f : {"thumb", "index", "middle", "ring", "pinky"}) {
    if ((n.find(std::string("_") + f + "_") != std::string::npos ||
         n.starts_with(std::string(f) + "_")) &&
        !n.ends_with("pinky_MC"))
      return k;
    ++k;
  }
  return 0;
}
Values self_depth(const HandMetricsModel &m, const HandFrames &frames) {
  const auto &geo = m.geometry.solver;
  Values depth(frames.surface.size(), 0);
  std::map<int, HandPoints> localpts;
  for (const auto &s : geo.surface)
    localpts[s.link].push_back(s.point);
  for (const auto &[li, pts] : localpts) {
    int part = finger(geo.link_names[li]);
    if (!part || pts.size() < 8)
      continue;
    auto hull = reduce_hand_object_part(pts, std::numeric_limits<int>::max());
    V3 center = V3::Zero();
    for (const auto &p : pts)
      center += p;
    center /= pts.size();
    double radius = 0;
    for (const auto &p : pts)
      radius = std::max(radius, (p - center).norm());
    for (size_t t = 0; t < frames.surface.size(); ++t)
      for (size_t i = 0; i < geo.surface.size(); ++i) {
        int other = finger(geo.link_names[geo.surface[i].link]);
        if (!other || other == part)
          continue;
        V3 p =
            local(frames.poses[t].at(geo.link_names[li]), frames.surface[t][i]);
        if ((p - center).norm() >= radius)
          continue;
        double d = -INFINITY;
        for (const auto &plane : hull.planes)
          d = std::max(d, plane.normal.dot(p) + plane.offset);
        depth[t] = std::max(depth[t], -1000 * d);
      }
  }
  return depth;
}
V3 closest_triangle(const V3 &p, const V3 &a, const V3 &b, const V3 &c) {
  constexpr double zero = 1e-13;
  auto dot3 = [](const V3 &a, const V3 &b) {
    return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
  };
  V3 ab = b - a, ac = c - a, ap = p - a;
  double d1 = dot3(ab, ap), d2 = dot3(ac, ap);
  if ((ab.array() == 0.).all()) {
    double d = dot3(ac, ac), t = d > 0 ? dot3(ap, ac) / d : 0.;
    return a + std::clamp(t, 0., 1.) * ac;
  }
  if (d1 < zero && d2 < zero)
    return a;
  V3 bp = p - b;
  double d3 = dot3(ab, bp), d4 = dot3(ac, bp);
  if (d3 > -zero && d4 <= d3)
    return b;
  double vc = d1 * d4 - d3 * d2;
  if (vc < zero && d1 > -zero && d3 < zero)
    return a + (d1 / (d1 - d3)) * ab;
  V3 cp = p - c;
  double d5 = dot3(ab, cp), d6 = dot3(ac, cp);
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
std::vector<umr::Vec3> kdpoints(const HandPoints &p) {
  std::vector<umr::Vec3> v;
  for (const auto &x : p)
    v.push_back({x.x(), x.y(), x.z()});
  return v;
}
// The human set uses the nearest triangle's majority label, while the robot
// may touch multiple labels at one object vertex. Areas are per (part,vertex).
Json f1_score(const std::vector<HandPoints> &surface,
              const std::vector<int> &sample_parts,
              const std::vector<HandPoints> &human_vertices,
              const std::vector<Eigen::Vector3i> &faces,
              const std::vector<int> &mano_parts,
              const std::vector<HandObjectBody> &bodies, double tau) {
  if (mano_parts.empty())
    return nullptr;
  if (!std::isfinite(tau) || tau <= 0)
    throw std::invalid_argument("HOI F1 threshold must be positive and finite");
  if (surface.empty())
    return nullptr;
  if (faces.empty())
    throw std::invalid_argument("HOI F1 human faces missing");
  for (const auto &hv : human_vertices) {
    if (hv.size() != mano_parts.size())
      throw std::invalid_argument("HOI F1 human labels mismatch");
    for (const auto &f : faces)
      for (int j = 0; j < 3; ++j)
        if (f[j] < 0 || size_t(f[j]) >= hv.size())
          throw std::invalid_argument("HOI F1 human face index");
  }
  if (surface.size() != human_vertices.size())
    throw std::invalid_argument("HOI F1 frame count mismatch");
  Values area;
  for (const auto &body : bodies) {
    Values a(body.mesh.vertices.size(), 0);
    for (const auto &f : body.mesh.faces) {
      double v =
          (body.mesh.vertices.at(f[1]) - body.mesh.vertices.at(f[0]))
              .cross(body.mesh.vertices.at(f[2]) - body.mesh.vertices.at(f[0]))
              .norm() /
          6.;
      for (int j = 0; j < 3; ++j)
        a.at(f[j]) += v;
    }
    area.insert(area.end(), a.begin(), a.end());
  }
  std::set<int> referenced;
  for (const auto &f : faces)
    for (int j = 0; j < 3; ++j)
      referenced.insert(f[j]);
  double edge = 0;
  for (const auto &f : faces)
    edge = std::max(
        edge,
        (human_vertices.at(0).at(f[0]) - human_vertices[0].at(f[1])).norm());
  double tp = 0, fp = 0, fn = 0;
  for (size_t t = 0; t < surface.size(); ++t) {
    HandPoints X;
    for (const auto &b : bodies) {
      Pose P = b.poses.empty() ? Pose(Pose::Identity()) : b.poses.at(t);
      for (const auto &v : b.mesh.vertices)
        X.push_back(world(P, v));
    }
    const auto &hv = human_vertices[t];
    if (hv.empty())
      throw std::invalid_argument("HOI F1 human vertices missing");
    HandPoints ref;
    for (int v : referenced)
      ref.push_back(hv.at(v));
    umr::KDTree ref_tree(kdpoints(ref));
    auto ref_nearest = ref_tree.query(kdpoints(X), 1);
    umr::KDTree human_tree(kdpoints(hv));
    auto nearest = human_tree.query(kdpoints(X), 1);
    std::set<std::pair<int, size_t>> H, B;
    for (size_t i = 0; i < X.size(); ++i) {
      if ((X[i] - hv.at(nearest[i])).norm() >= tau + edge)
        continue;
      // Match trimesh.nearby_faces, including its referenced-vertex
      // restriction. Exact equal-distance face ordering remains deterministic
      // file order here; Python's R-tree/NumPy ordering is not a portable
      // tie-breaking contract.
      const double radius = (X[i] - ref.at(ref_nearest[i])).norm() + 1e-8;
      std::array<double, 2> distance{INFINITY, INFINITY};
      std::array<int, 2> triangles{-1, -1};
      std::array<V3, 2> closest{V3::Zero(), V3::Zero()};
      for (size_t fi = 0; fi < faces.size(); ++fi) {
        const auto &f = faces[fi];
        V3 lo = hv[f[0]].cwiseMin(hv[f[1]]).cwiseMin(hv[f[2]]),
           hi = hv[f[0]].cwiseMax(hv[f[1]]).cwiseMax(hv[f[2]]);
        if ((lo.array() > (X[i].array() + radius)).any() ||
            (hi.array() < (X[i].array() - radius)).any())
          continue;
        if ((X[i] - X[i].cwiseMax(lo).cwiseMin(hi)).squaredNorm() > distance[1])
          continue;
        V3 cp = closest_triangle(X[i], hv[f[0]], hv[f[1]], hv[f[2]]);
        double d = (cp - X[i]).squaredNorm();
        if (d < distance[0]) {
          distance[1] = distance[0];
          triangles[1] = triangles[0];
          closest[1] = closest[0];
          distance[0] = d;
          triangles[0] = fi;
          closest[0] = cp;
        } else if (d < distance[1]) {
          distance[1] = d;
          triangles[1] = fi;
          closest[1] = cp;
        }
      }
      // trimesh.proximity.closest_point resolves its two almost-equidistant
      // candidates by the face normal, including their selected distance.
      int chosen = 0;
      if (triangles[1] >= 0 && distance[1] - distance[0] < 1e-8 &&
          distance[0] > 1e-8) {
        std::array<double, 2> dots;
        for (int j = 0; j < 2; ++j) {
          const auto &f = faces[triangles[j]];
          V3 normal = (hv[f[1]] - hv[f[0]]).cross(hv[f[2]] - hv[f[0]]);
          double norm = normal.norm();
          if (norm > 1e-13)
            normal /= norm;
          else
            normal.setZero();
          dots[j] = normal.dot(X[i] - closest[j]) / std::sqrt(distance[j]);
        }
        if (dots[1] > dots[0])
          chosen = 1;
      }
      if (triangles[chosen] >= 0 && distance[chosen] <= tau * tau) {
        const auto &f = faces[triangles[chosen]];
        int label = mano_parts.at(f[1]) == mano_parts.at(f[2])
                        ? mano_parts[f[1]]
                        : mano_parts.at(f[0]);
        H.emplace(label, i);
      }
    }
    if (surface[t].size() != sample_parts.size())
      throw std::invalid_argument("HOI F1 sample labels mismatch");
    for (int k = 0; k < 6; ++k) {
      HandPoints pts;
      for (size_t i = 0; i < sample_parts.size(); ++i)
        if (sample_parts[i] == k)
          pts.push_back(surface[t][i]);
      if (pts.empty())
        continue;
      umr::KDTree tree(kdpoints(pts));
      auto idx = tree.query(kdpoints(X), 1);
      for (size_t i = 0; i < X.size(); ++i)
        if ((X[i] - pts.at(idx[i])).norm() < tau)
          B.emplace(k, i);
    }
    for (auto pair : H)
      if (B.count(pair))
        tp += area[pair.second];
      else
        fn += area[pair.second];
    for (auto pair : B)
      if (!H.count(pair))
        fp += area[pair.second];
  }
  return tp + fn == 0 ? Json(nullptr)
                      : Json(2 * tp / std::max(2 * tp + fp + fn, 1e-18));
}
void prepare_dexterous(HoiMetricInput &in) {
  std::vector<HandObjectBody> parts = in.parts;
  if (parts.empty()) {
    HandObjectBody b;
    b.mesh.vertices = in.input.object_mesh.vertices;
    b.mesh.faces = in.input.object_mesh.faces;
    b.poses = in.input.object.object_poses;
    parts.push_back(std::move(b));
  }
  bool open = false;
  for (int k = 0; k < 2; ++k) {
    if (!in.dexterous[k]) {
      DexterousBenchInput dex;
      dex.scene.human = mano_hand_input(
          in.input.hands[k], in.input.rest_hands[k], in.input.body.fps);
      dex.scene.contact.kind = HandContactKind::Proximity;
      dex.scene.contact.threshold = .0045;
      dex.scene.contact.bodies = parts;
      if (k) {
        dex.scene.human = mirror_hand_scene(dex.scene.human);
        dex.scene.contact = mirror_hand_contacts(dex.scene.contact);
      }
      dex.grading_human = dex.scene.human;
      auto human =
          prepare_human_hand(dex.scene.human.motion, dex.scene.human.surface,
                             dex.scene.human.mapping, "right");
      auto weights = hand_proximity_contact(human.surface.vertices,
                                            dex.scene.contact.bodies, .0045)
                         .weights;
      HandContactPipeline pipeline;
      pipeline.episode_metadata = true;
      dex.grading_anchors = hand_anchors_from_weights(
          human, weights, HandContactKind::Proximity, pipeline);
      dex.scene.contact.anchors = dex.grading_anchors;
      for (const auto &b : dex.scene.contact.bodies) {
        auto solid = build_hoi_scoring_solid(b.mesh);
        double ratio = double(solid.cavity_voxels) /
                       std::max(size_t(1), solid.solid_voxels);
        if (ratio >= 1.) {
          dex.metric_solids.push_back(std::move(solid));
          open = true;
        } else
          dex.metric_solids.push_back(std::nullopt);
      }
      in.dexterous[k] = std::move(dex);
    } else
      for (const auto &solid : in.dexterous[k]->metric_solids)
        open |= solid.has_value();
  }
  in.input.meta.set("object_open_cavity", umr::Value::logical(open));
}
void dexterous_metrics(Json &o, const hoi::HoiResult &r,
                       const HoiMetricInput &in, RobotContext &ctx,
                       const Scene &s, const FrameGeometry &g, const Masks &m,
                       const Json &th, const FloatingReference &floating,
                       bool f1) {
  const int T = r.frames.size();
  bool full = T == int(in.input.object.object_poses.size());
  for (int t = 0; t < T; ++t)
    full &= r.frames[t] == t;
  if (full)
    for (int k = 0; k < 2; ++k) {
      if (!in.dexterous[k])
        continue;
      const auto &dex = *in.dexterous[k];
      const auto &model = ctx.hand_robot;
      const auto &geo = model.geometry.solver;
      const std::string pre = sides[k] + "_";
      Matrix q(T, 6 + ctx.composition.hand_joints[k].size());
      for (int t = 0; t < T; ++t) {
        Pose rel = r.object_poses[t].inverse() * g.palm[k][t];
        rel.block<3, 1>(0, 3) /= r.object_scale;
        Pose hp = in.input.object.object_poses[t] * rel;
        if (k)
          hp = mirror(hp, ctx.composition.hand_mirror);
        q.block<1, 3>(t, 0) = pos(hp).transpose();
        q.block<1, 3>(t, 3) = log(rot(hp)).transpose();
        for (size_t j = 0; j < ctx.composition.hand_joints[k].size(); ++j)
          q(t, 6 + j) = r.q(
              t, 7 + joint(r.joint_names, ctx.composition.hand_joints[k][j]));
      }
      auto hf = hand_frames(model, q, true);
      const auto &bodies = dex.scene.contact.bodies;
      bool exact = bodies.size() == 1;
      HandClipMetrics cm = evaluate_hand_clip(
          model, q, dex.grading_anchors,
          exact ? bodies : std::vector<HandObjectBody>{},
          exact ? dex.metric_solids
                : std::vector<std::optional<HandCavitySolid>>{});
      size_t n = cm.records.size();
      o[pre + "anchor_frames"] = n;
      o[pre + "eq18_source"] = exact ? "dexterous" : "grid";
      for (const auto &dc : th.at("contact_delta_mm")) {
        auto summary = from_value(
            cm.with_delta_c(dc.get<double>() * .001, model.pad_finger)
                .summary());
        o[pre + "contact" + tag(dc)] =
            n ? Json(100. * summary.at("n_established").get<double>() / n)
              : Json(nullptr);
      }
      std::vector<HandPoints> W = hf.surface;
      if (k)
        for (auto &f : W)
          for (auto &v : f)
            v.x() = -v.x();
      const auto eq18_active =
          eq18_contact_frames(dex.grading_anchors, cm.frame_has_anchor, exact);
      Values eq18;
      for (int t = 0; t < T; ++t)
        if (eq18_active[t]) {
          double depth = 0;
          if (exact && cm.penetration_mm)
            depth = cm.penetration_mm->at(t);
          else
            for (size_t j = 0; j < s.parts.size(); ++j)
              depth = std::max(
                  depth,
                  -1000 *
                      s.sdfs[j](local_points(s.human[t][j], W[t])).minCoeff());
          eq18.push_back(depth);
        }
      o[pre + "eq18_median"] = number(percentile(eq18, 50));
      std::optional<HandCavitySolid> free_solid;
      if (s.hand_free && exact && !dex.metric_solids.empty() &&
          dex.metric_solids[0]) {
        free_solid = dex.metric_solids[0];
        HandPoints pocket;
        const auto &hv = dex.grading_human.surface.vertices;
        for (size_t t = 0; t < hv.size(); ++t)
          for (const auto &v : hv[t])
            pocket.push_back(local(bodies[0].poses.empty()
                                       ? Pose(Pose::Identity())
                                       : bodies[0].poses.at(t),
                                   v));
        carve_hand_cavity_pocket(*free_solid, pocket,
                                 th.value("open_cavity_seed_mm", 6.) * .001,
                                 th.value("open_cavity_radius_mm", 10.) * .001);
      }
      // Compute each assigned link once, gathering only frames carrying its
      // anchors.
      Values depth(n, 0), filled(n, 0);
      std::map<size_t, std::vector<size_t>> by_pad;
      for (size_t i = 0; i < n; ++i)
        by_pad[cm.records[i].pad].push_back(i);
      for (const auto &[pad, ids] : by_pad) {
        std::vector<size_t> ts;
        for (size_t id : ids)
          ts.push_back(cm.records[id].frame);
        std::sort(ts.begin(), ts.end());
        ts.erase(std::unique(ts.begin(), ts.end()), ts.end());
        std::vector<HandPoints> samples;
        for (size_t t : ts) {
          HandPoints pts;
          for (size_t i = 0; i < geo.surface.size(); ++i)
            if (geo.surface[i].link == geo.pads.at(pad).link)
              pts.push_back(hf.surface[t][i]);
          if (pts.empty())
            throw std::invalid_argument(
                "HOI assigned pad link has no surface samples");
          samples.push_back(std::move(pts));
        }
        Values dd(ts.size(), 0), df(ts.size(), 0);
        if (exact) {
          HandObjectBody body = bodies[0];
          body.poses.clear();
          for (size_t t : ts)
            body.poses.push_back(bodies[0].poses.empty()
                                     ? Pose(Pose::Identity())
                                     : bodies[0].poses.at(t));
          auto mesh = hand_metrics_penetration(samples, body);
          Values solid(ts.size(), 0), pocket(ts.size(), 0);
          if (!dex.metric_solids.empty() && dex.metric_solids[0])
            solid = hand_metrics_cavity_penetration(
                samples, *dex.metric_solids[0], body.poses);
          if (free_solid)
            pocket = hand_metrics_cavity_penetration(samples, *free_solid,
                                                     body.poses);
          for (size_t i = 0; i < ts.size(); ++i) {
            df[i] = 1000 * std::max(mesh[i], solid[i]);
            dd[i] = free_solid ? 1000 * std::max(mesh[i], pocket[i]) : df[i];
          }
        } else
          for (size_t i = 0; i < ts.size(); ++i) {
            if (k)
              for (auto &v : samples[i])
                v.x() = -v.x();
            for (size_t j = 0; j < s.parts.size(); ++j)
              dd[i] = std::max(
                  dd[i],
                  -1000 * s.sdfs[j](local_points(s.human[ts[i]][j], samples[i]))
                              .minCoeff());
            df[i] = dd[i];
          }
        for (size_t id : ids) {
          size_t index =
              std::lower_bound(ts.begin(), ts.end(), cm.records[id].frame) -
              ts.begin();
          depth[id] = dd[index];
          filled[id] = df[index];
        }
      }
      for (const auto &pair : th.value("contact_pen_mm", Json::array()))
        for (const std::string suffix : {"", "_filled"}) {
          int established = 0;
          for (size_t i = 0; i < n; ++i) {
            const auto &a = cm.records[i];
            established += (a.inside || a.gap_mm <= pair[0].get<double>()) &&
                           a.nearest_sample_palmar &&
                           (suffix.empty() ? depth[i] : filled[i]) <=
                               pair[1].get<double>();
          }
          o[pre + "n_est_" + tag(pair[0]) + "_" + tag(pair[1]) + suffix] =
              n ? Json(established) : Json(nullptr);
          o[pre + "contact" + tag(pair[0]) + "_p" + tag(pair[1]) + suffix] =
              n ? Json(100. * established / n) : Json(nullptr);
        }
      auto self = self_depth(model, hf);
      o[pre + "finger_self_pct_gt2"] =
          pct(cmp(self, th.at("finger_self_mm").get<double>(), true));
      o[pre + "finger_self_max"] = maximum(self);
      o[pre + "f1_5"] = nullptr;
      if (f1 && n) {
        std::vector<int> sp;
        for (const auto &sample : geo.surface)
          sp.push_back(finger(geo.link_names[sample.link]));
        std::vector<int> mp;
        const int labels[16] = {0, 2, 2, 2, 3, 3, 3, 5, 5, 5, 4, 4, 4, 1, 1, 1};
        for (int v : in.input.hands[k].skinning_part) {
          if (v < 0 || v >= 16)
            throw std::invalid_argument("HOI MANO skinning label out of range");
          mp.push_back(labels[v]);
        }
        Json f = f1_score(hf.surface, sp, dex.grading_human.surface.vertices,
                          dex.grading_human.surface.faces, mp, bodies,
                          th.at("f1_tau_mm").get<double>() * .001);
        o[pre + "f1_5"] =
            f.is_number() ? Json(100 * f.get<double>()) : Json(nullptr);
      }
      if (!hf.keypoints.empty()) {
        std::vector<HandKeypoints> kh = in.input.hands[k].keypoints;
        if (k)
          for (auto &frame : kh)
            for (auto &v : frame)
              v.x() = -v.x();
        Json errors = hand_shape_errors(hf.keypoints, kh);
        for (const std::string key : {"e_dir", "e_key", "e_dist"}) {
          Values e = json_values(errors[key]);
          o[pre + key] = number(mean(e));
          o[pre + key + "_free"] = number(mean(select(e, m.free[k])));
        }
        for (auto pair : std::array<std::pair<std::string, std::string>, 2>{
                 {{"rot", "wrist_rot_obj"}, {"pos", "wrist_pos_obj"}}}) {
          Values e = json_values(errors[pair.first]),
                 chosen = select(e, m.contact[k]);
          o[pre + pair.second] = number(mean(chosen));
          o[pre + pair.second + "_max"] = number(maximum(chosen));
          int worst = -1;
          for (int t = 0; t < T; ++t)
            if (m.contact[k][t] && (worst < 0 || e[t] > e[worst]))
              worst = t;
          o[pre + pair.second + "_worst_frame"] =
              worst < 0 ? Json(nullptr) : Json(worst);
        }
        Mask sel(T);
        for (int t = 0; t < T; ++t)
          sel[t] = m.contact[k][t] || m.near[k][t];
        auto heights = [&](const std::vector<HandKeypoints> &kp) {
          Values h(T, INFINITY);
          for (int t = 0; t < T; ++t) {
            V3 p = V3::Zero();
            for (int j : {5, 9, 13, 17})
              p += kp[t][j];
            p /= 4;
            if (k)
              p.x() = -p.x();
            for (size_t j = 0; j < s.parts.size(); ++j) {
              Matrix x(1, 3);
              x.row(0) = local(s.human[t][j], p).transpose();
              h[t] = std::min(h[t], s.sdfs[j](x)[0]);
            }
          }
          return h;
        };
        auto h = heights(hf.keypoints);
        o[pre + "palm_height_median"] =
            number(1000 * percentile(select(h, sel), 50));
        if (floating[k] && floating[k]->rows() == T && count(sel)) {
          const Matrix &qf = *floating[k];
          if (qf.cols() != q.cols())
            throw std::invalid_argument(
                "HOI floating reference joint count mismatch");
          Values er, ep;
          for (int t = 0; t < T; ++t) {
            Pose pf = pose_from_q(qf, t);
            if (k)
              pf = mirror(pf, ctx.composition.hand_mirror);
            std::vector<int> votes(s.parts.size(), 0);
            HandPoints anchors;
            for (const auto &a : dex.grading_anchors.at(t))
              if (a.active) {
                V3 p = a.point;
                if (k)
                  p.x() = -p.x();
                anchors.push_back(p);
              }
            if (anchors.empty())
              anchors.push_back(pos(pf));
            for (const auto &p : anchors) {
              int nearest = 0;
              double best = INFINITY;
              for (size_t j = 0; j < s.parts.size(); ++j) {
                V3 x = local(s.human[t][j], p);
                for (const auto &v : s.parts[j].mesh.vertices) {
                  double d = (x - v).squaredNorm();
                  if (d < best) {
                    best = d;
                    nearest = j;
                  }
                }
              }
              ++votes[nearest];
            }
            size_t part =
                std::max_element(votes.begin(), votes.end()) - votes.begin();
            Pose rf = s.robot[t][part].inverse() * g.palm[k][t],
                 ff = s.human[t][part].inverse() * pf;
            rf.block<3, 1>(0, 3) /= r.object_scale;
            er.push_back(angle(rot(rf), rot(ff)));
            ep.push_back(1000 * (pos(rf) - pos(ff)).norm());
          }
          for (const std::string tag_ : {"contact", "near"}) {
            const Mask &mask = tag_ == "contact" ? m.contact[k] : m.near[k];
            o[pre + "palm_rot_vs_floating_" + tag_] =
                number(mean(select(er, mask)));
            o[pre + "palm_pos_vs_floating_" + tag_] =
                number(mean(select(ep, mask)));
          }
          o[pre + "palm_rot_vs_floating_contact_max"] =
              number(maximum(select(er, m.contact[k])));
          o[pre + "palm_pos_vs_floating_contact_max"] =
              number(maximum(select(ep, m.contact[k])));
          auto fh = heights(hand_frames(model, qf, true).keypoints);
          o[pre + "palm_height_floating_median"] =
              number(1000 * percentile(select(fh, sel), 50));
          Values diff;
          for (int t = 0; t < T; ++t)
            if (sel[t])
              diff.push_back(std::abs(h[t] - fh[t]));
          o[pre + "palm_height_absdiff_median"] =
              number(1000 * percentile(diff, 50));
        }
      }
    }
  int n = 0;
  for (const auto &side : sides)
    n += o.value(side + "_anchor_frames", 0);
  o["hands_anchor_frames"] = n;
  for (const auto &pair : th.value("contact_pen_mm", Json::array()))
    for (const std::string suffix : {"", "_filled"}) {
      double est = 0;
      for (const auto &side : sides) {
        auto key =
            side + "_n_est_" + tag(pair[0]) + "_" + tag(pair[1]) + suffix;
        if (o.contains(key) && o[key].is_number())
          est += o[key].get<double>();
      }
      o["hands_contact" + tag(pair[0]) + "_p" + tag(pair[1]) + suffix] =
          n ? Json(100 * est / n) : Json(nullptr);
    }
  std::vector<std::string> weighted{"f1_5"};
  for (const auto &dc : th.at("contact_delta_mm"))
    weighted.push_back("contact" + tag(dc));
  for (const auto &key : weighted) {
    double sum = 0, w = 0;
    for (const auto &side : sides) {
      int a = o.value(side + "_anchor_frames", 0);
      if (a && o.contains(side + "_" + key) &&
          o[side + "_" + key].is_number()) {
        sum += a * o[side + "_" + key].get<double>();
        w += a;
      }
    }
    o["hands_" + key] = w ? number(sum / w) : Json(nullptr);
  }
  for (auto key : {"e_dir", "e_key", "e_dist", "e_dir_free", "e_key_free",
                   "e_dist_free", "wrist_rot_obj", "wrist_pos_obj",
                   "eq18_median", "finger_self_pct_gt2", "palm_height_median",
                   "palm_height_floating_median", "palm_height_absdiff_median",
                   "palm_rot_vs_floating_contact", "palm_rot_vs_floating_near",
                   "palm_pos_vs_floating_contact", "palm_pos_vs_floating_near"})
    aggregate(o, key);
}
} // namespace

Json hand_shape_errors(const std::vector<HandKeypoints> &robot,
                       const std::vector<HandKeypoints> &human_kp) {
  if (robot.size() != human_kp.size())
    throw std::invalid_argument("HOI hand shape frame count mismatch");
  Json o;
  for (auto key : {"e_dir", "e_key", "e_dist", "rot", "pos"})
    o[key] = Json::array();
  for (size_t t = 0; t < robot.size(); ++t) {
    const auto &r = robot[t];
    const auto &h = human_kp[t];
    InteractionKeypoints rmat, hmat;
    for (int j = 0; j < 21; ++j) {
      rmat.row(j) = r[j].transpose();
      hmat.row(j) = h[j].transpose();
    }
    R3 rr = interaction_palm_frame(rmat), rh = interaction_palm_frame(hmat);
    double ed = 0, ek = 0, dist = 0;
    for (int j = 0; j < 5; ++j) {
      int tip = 4 + 4 * j, base = 1 + 4 * j;
      V3 ar = rr.transpose() * (r[tip] - r[base]),
         ah = rh.transpose() * (h[tip] - h[base]);
      ed += angle(ar, ah);
      ek += (rr.transpose() * (r[tip] - r[0]) / (r[9] - r[0]).norm() -
             rh.transpose() * (h[tip] - h[0]) / (h[9] - h[0]).norm())
                .norm();
      if (j)
        dist += std::abs((r[tip] - r[4]).norm() - (h[tip] - h[4]).norm());
    }
    V3 mr = V3::Zero(), mh = V3::Zero();
    for (int j : {5, 9, 13, 17}) {
      mr += r[j];
      mh += h[j];
    }
    o["e_dir"].push_back(number(ed / 5));
    o["e_key"].push_back(number(100 * ek / 5));
    o["e_dist"].push_back(number(1000 * dist / 4));
    o["rot"].push_back(number(angle(rr, rh)));
    o["pos"].push_back(number(250 * (mr - mh).norm()));
  }
  return o;
}
std::vector<std::string> human_scene_rows(const Json &th) {
  std::vector<std::string> pooled, side, out;
  for (const auto &p : th.value("contact_pen_mm", Json::array()))
    for (const std::string suffix : {"", "_filled"}) {
      pooled.push_back("contact" + tag(p[0]) + "_p" + tag(p[1]) + suffix);
      side.push_back("n_est_" + tag(p[0]) + "_" + tag(p[1]) + suffix);
    }
  for (const auto &dc : th.value("contact_delta_mm", Json::array()))
    pooled.push_back("contact" + tag(dc));
  for (auto k : {"f1_5", "eq18_median", "wrist_pos_obj", "palm_height_median",
                 "palm_height_absdiff_median", "palm_pos_vs_floating_contact",
                 "palm_pos_vs_floating_near"})
    pooled.push_back(k);
  for (auto k : {"wrist_pos_obj_max", "wrist_pos_obj_worst_frame",
                 "palm_pos_vs_floating_contact_max"})
    side.push_back(k);
  for (const auto &s : sides) {
    for (const auto &k : pooled)
      out.push_back(s + "_" + k);
    for (const auto &k : side)
      out.push_back(s + "_" + k);
  }
  for (const auto &k : pooled)
    out.push_back("hands_" + k);
  return out;
}
void guard_object_scale(Json &o, const Json &th, const std::string &clip,
                        double scale, bool allow) {
  if (std::abs(scale - 1.) <= 1e-6)
    return;
  o["object_scale_not_1"] = true;
  std::cerr << clip << ": object_scale " << scale
            << " != 1; human-scene metrics "
            << (allow ? "kept as requested and biased" : "set to null") << '\n';
  if (!allow)
    for (const auto &key : human_scene_rows(th))
      if (o.contains(key))
        o[key] = nullptr;
}
std::vector<unsigned char> anchor_contact_frames(const HandAnchors &anchors) {
  Mask out(anchors.size(), 0);
  for (size_t t = 0; t < anchors.size(); ++t)
    for (const auto &a : anchors[t])
      out[t] |= a.active;
  return out;
}
std::vector<unsigned char> eq18_contact_frames(const HandAnchors &anchors,
                                               const std::vector<bool> &mapped,
                                               bool exact) {
  if (anchors.size() != mapped.size())
    throw std::invalid_argument("HOI Eq18 mask frame count mismatch");
  // Grid Eq18 includes active human regions even when no robot pad maps to
  // them.
  if (!exact)
    return anchor_contact_frames(anchors);
  return Mask(mapped.begin(), mapped.end());
}
std::vector<unsigned char>
free_contact_frames(const std::vector<unsigned char> &contact, int margin) {
  if (margin < 0)
    throw std::invalid_argument("HOI free-frame margin must be nonnegative");
  Mask out(contact.size(), 1);
  for (size_t t = 0; t < contact.size(); ++t)
    if (contact[t]) {
      size_t lo = t > size_t(margin) ? t - margin : 0,
             hi = std::min(contact.size(), t + size_t(margin) + 1);
      std::fill(out.begin() + lo, out.begin() + hi, 0);
    }
  return out;
}
void prepare_hoi_metric_input(HoiMetricInput &in) { prepare_dexterous(in); }
Json contact_f1(const std::vector<HandPoints> &robot_surface,
                const std::vector<int> &robot_parts,
                const std::vector<HandPoints> &human_vertices,
                const std::vector<Eigen::Vector3i> &human_faces,
                const std::vector<int> &human_parts,
                const std::vector<HandObjectBody> &objects, double tau) {
  return f1_score(robot_surface, robot_parts, human_vertices, human_faces,
                  human_parts, objects, tau);
}
Json evaluate_result(const hoi::HoiResult &r, const HoiMetricInput &input,
                     RobotContext &ctx, const Json &config,
                     const FloatingReference &floating, bool allow, bool f1,
                     bool dexterous) {
  if (!ctx.mj)
    throw std::invalid_argument("HOI evaluator requires a robot context");
  if (r.frames.empty() || r.q.rows() != int(r.frames.size()) ||
      r.q.cols() != 7 + int(r.joint_names.size()) ||
      r.object_poses.size() != r.frames.size())
    throw std::invalid_argument(
        "HOI result frame/configuration shape mismatch");
  if (!r.q.allFinite() || !std::isfinite(r.object_scale) ||
      r.object_scale <= 0 || !std::isfinite(r.fps) || r.fps < 0)
    throw std::invalid_argument(
        "HOI nonfinite result or nonpositive object scale");
  const HoiMetricInput *in = &input;
  std::optional<HoiMetricInput> prepared;
  if (!input.dexterous[0] || !input.dexterous[1]) {
    prepared = input;
    prepare_dexterous(*prepared);
    in = &*prepared;
  }
  const auto &clip = in->input;
  for (auto f : r.frames)
    if (f < 0 || size_t(f) >= clip.object.object_poses.size())
      throw std::invalid_argument("HOI result frame outside input crop");
  const Json meta = from_value(r.meta);
  if (meta.contains("input") && meta["input"].is_object() &&
      meta["input"].contains("source_frames")) {
    Json cm = from_value(clip.meta);
    if (cm.contains("source_frames") &&
        meta["input"]["source_frames"] != cm["source_frames"])
      throw std::invalid_argument("HOI result was made on other source frames");
  }
  Json cfg = config.empty() ? load_metrics_config() : config;
  const auto &th = cfg.at("thresholds");
  Matrix q(r.q.rows(), 7 + ctx.mj->joint_names.size());
  q.leftCols(7) = r.q.leftCols(7);
  for (size_t j = 0; j < ctx.mj->joint_names.size(); ++j)
    q.col(7 + j) = r.q.col(7 + joint(r.joint_names, ctx.mj->joint_names[j]));
  auto s = scene(r, *in, th);
  auto g = eval_mj_frames(q, s.robot, r.object_scale, s.sdfs, s.hand_sdfs,
                          s.table, s.center, s.half, ctx);
  Json cm = from_value(clip.meta);
  Json out = {{"clip", r.clip},
              {"method", r.method},
              {"robot", r.robot},
              {"frames", r.frames.size()},
              {"fps", r.fps ? r.fps : 30.},
              {"object", cm.value("object", Json(nullptr))},
              {"dataset", cm.value("dataset", Json(nullptr))},
              {"tags", in->tags},
              {"parts", s.names},
              {"object_scale", r.object_scale}};
  double scale = human_scale(*in, ctx);
  out["s"] = scale;
  auto masks = contact(out, r, *in, s, g, th);
  if (dexterous)
    dexterous_metrics(out, r, *in, ctx, s, g, masks, th, floating, f1);
  guard_object_scale(out, th, r.clip, r.object_scale, allow);
  body_object(out, r, *in, ctx, s, g, q, th, scale);
  Json timing = from_value(r.timing);
  out["solve_s"] = timing.value("solve_s", Json(nullptr));
  out["compile_s"] = timing.value("compile_s", Json(nullptr));
  out["solve_fps"] =
      out["solve_s"].is_number() && out["solve_s"].get<double>() != 0
          ? number(r.frames.size() / out["solve_s"].get<double>())
          : Json(nullptr);
  out["timing"] = Json::object();
  out["stage_solve_s"] = Json::object();
  for (auto it = timing.begin(); it != timing.end(); ++it) {
    if (it.value().is_number() || it.value().is_boolean())
      out["timing"][it.key()] = it.value();
    if (it.key().ends_with("_solve_s"))
      out["stage_solve_s"][it.key().substr(0, it.key().size() - 8)] =
          it.value();
  }
  out["gates"] = check_gates(out, cfg);
  out.update(pass_keys(out["gates"], cfg));
  return out;
}
} // namespace htmr::emr::eval::hoi_eval
