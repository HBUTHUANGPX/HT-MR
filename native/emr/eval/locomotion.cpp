#include "locomotion.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <numeric>
#include <set>
#include <sstream>
namespace htmr::emr::eval {
namespace {
constexpr double pi = 3.14159265358979323846,
                 nan = std::numeric_limits<double>::quiet_NaN();
using V = std::vector<double>;
using KP = std::map<std::string, Matrix>;
const std::vector<std::string> ees = {"l_wrist", "r_wrist", "l_ankle",
                                      "r_ankle"};
const std::vector<std::string> kp_names = {
    "l_hip",   "r_hip",   "l_knee",     "r_knee",     "l_ankle", "r_ankle",
    "l_toe",   "r_toe",   "l_shoulder", "r_shoulder", "l_elbow", "r_elbow",
    "l_wrist", "r_wrist", "neck",       "head"};
const std::vector<std::array<std::string, 3>> limbs = {
    {"l_upper_arm", "l_shoulder", "l_elbow"},
    {"r_upper_arm", "r_shoulder", "r_elbow"},
    {"l_forearm", "l_elbow", "l_wrist"},
    {"r_forearm", "r_elbow", "r_wrist"},
    {"l_thigh", "l_hip", "l_knee"},
    {"r_thigh", "r_hip", "r_knee"},
    {"l_shank", "l_knee", "l_ankle"},
    {"r_shank", "r_knee", "r_ankle"},
    {"spine", "hip_center", "shoulder_center"}};
double mean(const V &v) {
  return v.empty() ? nan : std::accumulate(v.begin(), v.end(), 0.) / v.size();
}
double percentile(V v, double p) {
  if (v.empty())
    return nan;
  std::sort(v.begin(), v.end());
  double x = (v.size() - 1) * p / 100.;
  size_t i = size_t(x);
  return v[i] + (v[std::min(i + 1, v.size() - 1)] - v[i]) * (x - i);
}
V values(const Matrix &m) {
  V v;
  for (int i = 0; i < m.rows(); ++i)
    for (int j = 0; j < m.cols(); ++j)
      v.push_back(m(i, j));
  return v;
}
double rms(const Matrix &m) {
  return m.size() ? std::sqrt(m.squaredNorm() / m.size()) : nan;
}
double magnitude_rms(const Matrix &m) {
  return m.rows() ? std::sqrt(m.squaredNorm() / m.rows()) : nan;
}
Matrix diff(Matrix m, int order, double fps) {
  for (int k = 0; k < order; ++k) {
    if (m.rows() < 2)
      return Matrix(0, m.cols());
    m = ((m.bottomRows(m.rows() - 1) - m.topRows(m.rows() - 1)) * fps).eval();
  }
  return m;
}
double angle(const Eigen::Vector3d &a, const Eigen::Vector3d &b) {
  return std::acos(std::clamp(
             a.dot(b) / (std::max(a.norm(), 1e-9) * std::max(b.norm(), 1e-9)),
             -1., 1.)) *
         180 / pi;
}
double rotation_angle(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b) {
  return std::acos(std::clamp(((a.transpose() * b).trace() - 1) / 2, -1., 1.));
}
double wrap(double x) { return x - 2 * pi * std::floor((x + pi) / (2 * pi)); }
void centers(KP &kp) {
  kp["hip_center"] = (kp.at("l_hip") + kp.at("r_hip")) * .5;
  kp["shoulder_center"] = (kp.at("l_shoulder") + kp.at("r_shoulder")) * .5;
}
Json lengths(KP kp, double p) {
  centers(kp);
  V leg, arm, trunk;
  for (int t = 0; t < kp.begin()->second.rows(); ++t) {
    auto seg = [&](std::string a, std::string b) {
      return (kp.at(a).row(t) - kp.at(b).row(t)).norm();
    };
    leg.push_back(.5 * (seg("l_hip", "l_knee") + seg("l_knee", "l_ankle") +
                        seg("r_hip", "r_knee") + seg("r_knee", "r_ankle")));
    arm.push_back(.5 *
                  (seg("l_shoulder", "l_elbow") + seg("l_elbow", "l_wrist") +
                   seg("r_shoulder", "r_elbow") + seg("r_elbow", "r_wrist")));
    trunk.push_back(seg("hip_center", "shoulder_center"));
  }
  double l = percentile(leg, 50), a = percentile(arm, 50),
         tr = percentile(trunk, p);
  return {{"leg", l}, {"arm", a}, {"trunk", tr}, {"total", l + a + tr}};
}
std::string region(std::string n) {
  std::transform(n.begin(), n.end(), n.begin(), ::tolower);
  std::string side = n.find("left") != n.npos    ? "l_"
                     : n.find("right") != n.npos ? "r_"
                                                 : "";
  auto has = [&](std::initializer_list<const char *> keys) {
    for (auto k : keys)
      if (n.find(k) != n.npos)
        return true;
    return false;
  };
  if (!side.empty() && has({"hip", "knee", "ankle", "toe", "foot"}))
    return side + "leg";
  if (!side.empty() && has({"shoulder", "elbow", "wrist", "hand"}))
    return side + "arm";
  if (has({"waist", "torso", "spine"}))
    return "torso";
  if (has({"head", "neck"}))
    return "head";
  return "";
}
struct Human {
  KP kp;
  std::vector<Eigen::Matrix3d> rot;
  std::map<std::string, V> steps;
};
Human reference(const HumanMotion &m) {
  Human h;
  const bool soma = m.human_model == "soma";
  if (!soma && m.human_model != "smplx")
    throw std::invalid_argument("unsupported human model: " + m.human_model);
  std::vector<std::string> names =
      soma ? std::vector<std::string>{"LeftLeg",     "RightLeg",
                                      "LeftShin",    "RightShin",
                                      "LeftFoot",    "RightFoot",
                                      "LeftToeBase", "RightToeBase",
                                      "LeftArm",     "RightArm",
                                      "LeftForeArm", "RightForeArm",
                                      "LeftHand",    "RightHand",
                                      "Neck1",       "Head"}
           : std::vector<std::string>{
                 "left_hip",      "right_hip",      "left_knee",  "right_knee",
                 "left_ankle",    "right_ankle",    "left_foot",  "right_foot",
                 "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
                 "left_wrist",    "right_wrist",    "neck",       "head"};
  int T = m.num_frames(), J = m.joint_names.size();
  for (size_t k = 0; k < names.size(); ++k) {
    Matrix p(T, 3);
    int j = m.index(names[k]);
    for (int t = 0; t < T; ++t)
      p.row(t) = m.positions[t * J + j];
    h.kp[kp_names[k]] = p;
  }
  Eigen::Matrix3d axes;
  axes << 0, 1, 0, 0, 0, 1, 1, 0, 0;
  int pelvis = m.index(soma ? "Hips" : "pelvis");
  for (int t = 0; t < T; ++t)
    h.rot.push_back(m.rotations[t * J + pelvis] * axes);
  std::vector<std::pair<std::string, std::vector<std::string>>> regions =
      soma
          ? std::vector<std::pair<
                std::string,
                std::vector<std::string>>>{{"l_leg",
                                            {"LeftLeg", "LeftShin", "LeftFoot",
                                             "LeftToeBase"}},
                                           {"r_leg",
                                            {"RightLeg", "RightShin",
                                             "RightFoot", "RightToeBase"}},
                                           {"torso",
                                            {"Spine1", "Spine2", "Chest"}},
                                           {"head", {"Neck1", "Head"}},
                                           {"l_arm",
                                            {"LeftShoulder", "LeftArm",
                                             "LeftForeArm", "LeftHand"}},
                                           {"r_arm",
                                            {"RightShoulder", "RightArm",
                                             "RightForeArm", "RightHand"}}}
          : std::vector<std::pair<std::string, std::vector<std::string>>>{
                {"l_leg", {"left_hip", "left_knee", "left_ankle", "left_foot"}},
                {"r_leg",
                 {"right_hip", "right_knee", "right_ankle", "right_foot"}},
                {"torso", {"spine1", "spine2", "spine3"}},
                {"head", {"neck", "head"}},
                {"l_arm",
                 {"left_collar", "left_shoulder", "left_elbow", "left_wrist"}},
                {"r_arm",
                 {"right_collar", "right_shoulder", "right_elbow",
                  "right_wrist"}}};
  for (auto &[r, js] : regions) {
    V v(T, 0);
    for (auto &name : js) {
      int j = m.index(name), p = m.parents[j];
      auto local = [&](int t) -> Eigen::Matrix3d {
        return p < 0 ? m.rotations[t * J + j]
                     : (m.rotations[t * J + p].transpose() *
                        m.rotations[t * J + j])
                           .eval();
      };
      for (int t = 1; t < T; ++t)
        v[t] = std::max(v[t], rotation_angle(local(t - 1), local(t)));
    }
    h.steps[r] = v;
  }
  centers(h.kp);
  return h;
}
Matrix human_contacts(const KP &kp, double fps) {
  int T = kp.begin()->second.rows();
  Matrix out = Matrix::Zero(T, 2);
  for (auto part : {"ankle", "toe"}) {
    V heights;
    for (int t = 0; t < T; ++t)
      for (auto s : {"l_", "r_"})
        heights.push_back(kp.at(std::string(s) + part)(t, 2));
    double floor = percentile(heights, 5);
    for (int s = 0; s < 2; ++s) {
      auto &p = kp.at(std::string(s ? "r_" : "l_") + part);
      V d(std::max(0, T - 1));
      for (int t = 0; t < T - 1; ++t)
        d[t] = (p.row(t + 1) - p.row(t)).norm() * fps;
      for (int t = 0; t < T; ++t) {
        double v = T < 2        ? 0
                   : t == 0     ? d[0]
                   : t == T - 1 ? d.back()
                                : .5 * (d[t] + d[t - 1]);
        if (p(t, 2) < floor + .03 && v < .3)
          out(t, s) = 1;
      }
    }
  }
  return out;
}
struct Ground {
  Matrix height;
  Eigen::VectorXd depth;
};
Ground contacts(const GeometryTrajectory &g, const Matrix &human, double fps,
                Json &row, Json &extra, const std::string &prefix) {
  int T = human.rows();
  Matrix height(T, 2), speed(T, 2);
  for (int s = 0; s < 2; ++s)
    for (int t = 0; t < T; ++t) {
      const auto &p = g.foot_points[s][t];
      int idx = 0;
      double low = INFINITY;
      for (int k = 0; k < p.rows(); ++k) {
        double z = p(k, 2) - g.foot_radius[s][k];
        if (z < low) {
          low = z;
          idx = k;
        }
      }
      height(t, s) = low;
      speed(t, s) =
          (g.foot_points[s][(t + 1) % T].row(idx).head(2) - p.row(idx).head(2))
              .norm() *
          fps;
    }
  if (T > 1)
    speed.row(T - 1) = speed.row(T - 2);
  Eigen::VectorXd depth(T);
  for (int t = 0; t < T; ++t)
    depth[t] = std::max(0., -height.row(t).minCoeff());
  auto put = [&](const std::string &k, double v) { row[prefix + k] = v; };
  auto fraction = [&](const Eigen::VectorXd &v, double tol) {
    return (v.array() > tol).cast<double>().mean();
  };
  V penetrated;
  for (double d : depth)
    if (d > .001)
      penetrated.push_back(d);
  put("foot_pen_max_m", depth.maxCoeff());
  put("foot_pen_mean_m", penetrated.empty() ? 0 : mean(penetrated));
  put("foot_pen_frac", fraction(depth, .001));
  put("body_pen_max_m", g.floor_pen_body.maxCoeff());
  put("body_pen_frac", fraction(g.floor_pen_body, .001));
  for (double tol : {.002, .003, .005, .01}) {
    auto tag = std::to_string(int(std::round(tol * 1000))) + "mm";
    put("foot_pen_frac_" + tag, fraction(depth, tol));
    put("body_pen_frac_" + tag, fraction(g.floor_pen_body, tol));
  }
  for (auto kind : {"robot", "joint", "human"}) {
    V speeds;
    for (int t = 0; t < T; ++t)
      for (int s = 0; s < 2; ++s) {
        bool ok = std::string(kind) == "human"
                      ? human(t, s)
                      : height(t, s) < .02 &&
                            (std::string(kind) != "joint" || human(t, s));
        if (ok)
          speeds.push_back(speed(t, s));
      }
    put(std::string("skate_") + kind + "_mps", mean(speeds));
    put(std::string("skate_") + kind + "_p95_mps", percentile(speeds, 95));
    if (std::string(kind) != "human")
      put(std::string(kind) == "robot" ? "robot_contact_frac"
                                       : "skate_joint_contact_frac",
          double(speeds.size()) / (T * 2));
  }
  V floating, low;
  double count = 0;
  for (int t = 0; t < T; ++t) {
    low.push_back(height.row(t).minCoeff());
    for (int s = 0; s < 2; ++s)
      if (human(t, s)) {
        floating.push_back(std::max(0., height(t, s)));
        count += height(t, s) > .03;
      }
  }
  put("float_mean_m", mean(floating));
  put("float_frac", floating.empty() ? nan : count / floating.size());
  put("self_coll_frac", fraction(g.self_pen, .001));
  put("self_pen_max_m", g.self_pen.maxCoeff());
  extra[prefix + "foot_height_p5_p50_m"] = {percentile(low, 5),
                                            percentile(low, 50)};
  std::vector<std::pair<std::pair<std::string, std::string>, int>> pairs;
  for (const auto &key : g.self_pair_order)
    pairs.emplace_back(key, g.self_pairs.at(key));
  std::stable_sort(pairs.begin(), pairs.end(),
                   [](auto &a, auto &b) { return a.second > b.second; });
  auto top = Json::array();
  for (size_t i = 0; i < std::min(size_t(8), pairs.size()); ++i)
    top.push_back({{"bodies", {pairs[i].first.first, pairs[i].first.second}},
                   {"frames", pairs[i].second}});
  extra[prefix + "self_collision_pairs_top"] = top;
  return {height, depth};
}
} // namespace
std::pair<Json, Json> evaluate_locomotion(RobotModel &model,
                                          const HumanMotion &motion,
                                          const Matrix &qpos, double fps,
                                          const Matrix &own) {
  if (!qpos.rows() || !qpos.allFinite() || !(fps > 0))
    throw std::invalid_argument("empty/nonfinite trajectory or invalid fps");
  if (motion.num_frames() != size_t(qpos.rows()))
    throw std::invalid_argument("robot/human frame count mismatch");
  auto h = reference(motion);
  auto tr = model.run(qpos);
  auto r = tr.keypoints;
  centers(r);
  int T = qpos.rows();
  Matrix q = qpos.rightCols(qpos.cols() - 7);
  Json row = Json::object(), extra = Json::object();
  auto hl = lengths(h.kp, 95), rl = lengths(model.zero_pose_keypoints(), 50);
  double scale = rl["total"].get<double>() / hl["total"].get<double>();
  extra["human_lengths_m"] = hl;
  extra["robot_lengths_m"] = rl;
  row["eval_scale"] = scale;
  Matrix limb(T, limbs.size()), ee(T, 4), rot(T, 10);
  V speeds(T, 0), geo, heading, sins, coss;
  for (int t = 0; t < T; ++t) {
    for (size_t j = 0; j < limbs.size(); ++j) {
      auto &l = limbs[j];
      limb(t, j) = angle(h.kp.at(l[2]).row(t) - h.kp.at(l[1]).row(t),
                         r.at(l[2]).row(t) - r.at(l[1]).row(t));
    }
    double g = rotation_angle(h.rot[t], tr.pelvis_rot[t]) * 180 / pi;
    geo.push_back(g);
    rot.block(t, 0, 1, 9) = limb.row(t);
    rot(t, 9) = g;
    int ax = std::abs(h.rot[t](2, 0)) <= std::abs(h.rot[t](2, 1)) ? 0 : 1;
    double hy = wrap(std::atan2(h.rot[t](1, ax), h.rot[t](0, ax)) -
                     (ax ? pi / 2 : 0)),
           ry = wrap(
               std::atan2(tr.pelvis_rot[t](1, ax), tr.pelvis_rot[t](0, ax)) -
               (ax ? pi / 2 : 0));
    double dy = wrap(ry - hy);
    heading.push_back(std::abs(dy) * 180 / pi);
    sins.push_back(std::sin(dy));
    coss.push_back(std::cos(dy));
    Eigen::Matrix3d
        yh = Eigen::AngleAxisd(hy, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
        yr = Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    for (int j = 0; j < 4; ++j) {
      Eigen::Vector3d
          hv = (h.kp.at(ees[j]).row(t) - h.kp.at("hip_center").row(t))
                   .transpose(),
          rv = (r.at(ees[j]).row(t) - r.at("hip_center").row(t)).transpose();
      ee(t, j) = (yh.transpose() * hv * scale - yr.transpose() * rv).norm();
      if (t) {
        Eigen::Vector3d prev =
            (h.kp.at(ees[j]).row(t - 1) - h.kp.at("hip_center").row(t - 1))
                .transpose();
        speeds[t] = std::max(speeds[t], (hv - prev).norm() * fps);
      }
    }
  }
  if (T > 1)
    speeds[0] = speeds[1];
  double fast_threshold = percentile(speeds, 90);
  V fast;
  for (int t = 0; t < T; ++t)
    if (speeds[t] >= fast_threshold)
      for (int j = 0; j < limb.cols(); ++j)
        fast.push_back(limb(t, j));
  row["limb_err_mean_deg"] = limb.mean();
  row["limb_err_p99_deg"] = percentile(values(limb), 99);
  row["limb_err_fast_deg"] = mean(fast);
  extra["limb_err_deg"] = Json::object();
  for (size_t j = 0; j < limbs.size(); ++j)
    extra["limb_err_deg"][limbs[j][0]] = limb.col(j).mean();
  for (auto group : {"upper_arm", "forearm", "thigh", "shank", "spine"}) {
    V v;
    for (size_t j = 0; j < limbs.size(); ++j)
      if (limbs[j][0].ends_with(group))
        v.push_back(limb.col(j).mean());
    row[std::string("limb_err_") + group + "_deg"] = mean(v);
  }
  row["root_rot_err_deg"] = mean(geo);
  row["heading_err_deg"] = mean(heading);
  row["heading_offset_deg"] = std::atan2(mean(sins), mean(coss)) * 180 / pi;
  row["ee_err_m"] = ee.mean();
  row["ee_hand_err_m"] = ee.leftCols(2).mean();
  row["ee_foot_err_m"] = ee.rightCols(2).mean();
  row["ee_err_p99_m"] = percentile(values(ee), 99);
  Matrix hd = h.kp.at("hip_center").leftCols(2).rowwise() -
              h.kp.at("hip_center").row(0).head(2),
         rd = r.at("hip_center").leftCols(2).rowwise() -
              r.at("hip_center").row(0).head(2);
  V traj;
  for (int t = 0; t < T; ++t)
    traj.push_back((hd.row(t) * scale - rd.row(t)).norm());
  row["root_xy_err_mean_m"] = mean(traj);
  row["root_xy_err_final_m"] = traj.back();
  double travel = hd.squaredNorm() > 1e-12
                      ? (hd.array() * rd.array()).sum() / hd.squaredNorm()
                      : nan;
  row["root_travel_scale"] = travel;
  V shape;
  for (int t = 0; t < T; ++t)
    shape.push_back((hd.row(t) * travel - rd.row(t)).norm());
  row["root_xy_shape_err_mean_m"] = mean(shape);
  auto hc = human_contacts(h.kp, fps);
  extra["human_contact_frac"] = {hc.col(0).mean(), hc.col(1).mean()};
  auto ground = contacts(tr.evaluation, hc, fps, row, extra, "");
  contacts(tr.bench, hc, fps, row, extra, "bench_");
  for (auto key : {"ground", "self"}) {
    Eigen::VectorXd depth =
        std::string(key) == "ground"
            ? ground.depth.cwiseMax(tr.evaluation.floor_pen_body)
            : tr.evaluation.self_pen;
    V over;
    for (double v : depth)
      if (v > .01)
        over.push_back(v);
    row[std::string("lit_") + key + "_pen_frac"] = double(over.size()) / T;
    row[std::string("lit_") + key + "_pen_depth_m"] =
        over.empty() ? 0 : mean(over);
  }
  std::vector<std::string> pos_names = {
      "l_hip",      "r_hip",      "l_knee",  "r_knee",  "l_ankle", "r_ankle",
      "l_shoulder", "r_shoulder", "l_elbow", "r_elbow", "l_wrist", "r_wrist"};
  Matrix local(T, pos_names.size()), global(T, pos_names.size());
  Eigen::RowVector3d h0 = h.kp.at("hip_center").row(0),
                     r0 = r.at("hip_center").row(0);
  h0.z() = r0.z() = 0;
  int faithful = 0, faithful_mean = 0;
  for (int t = 0; t < T; ++t) {
    for (size_t j = 0; j < pos_names.size(); ++j) {
      auto &k = pos_names[j];
      local(t, j) =
          (scale * (h.kp.at(k).row(t) - h.kp.at("hip_center").row(t)) -
           (r.at(k).row(t) - r.at("hip_center").row(t)))
              .norm();
      global(t, j) =
          (scale * (h.kp.at(k).row(t) - h0) + r0 - r.at(k).row(t)).norm();
    }
    faithful += local.row(t).maxCoeff() < .1 && rot.row(t).maxCoeff() < 10;
    faithful_mean += local.row(t).mean() < .1 && rot.row(t).mean() < 10;
  }
  row["lit_mpjpe_m"] = local.mean();
  row["lit_g_mpjpe_m"] = global.mean();
  row["lit_fidelity_frac"] = double(faithful) / T;
  row["lit_fidelity_mean_frac"] = double(faithful_mean) / T;
  int jumps = 0, unexplained = 0, near = 0, feasible = 0, vel_viol = 0,
      step_frames = 0, worst_t = 0, worst_j = 0, previous_hit = -100;
  double max_step = -1, vel_ratio = 0;
  Json starts = Json::array();
  for (int t = 0; t < T; ++t) {
    bool jump = false, un = false, n = false, ok = true, vbad = false;
    double max_src = 0;
    for (auto &[k, v] : h.steps)
      max_src = std::max(max_src, v[t]);
    for (int j = 0; j < q.cols(); ++j) {
      double lo = model.limits(j, 0), hi = model.limits(j, 1),
             step = t ? std::abs(q(t, j) - q(t - 1, j)) : 0;
      n |= q(t, j) < lo + .05 || q(t, j) > hi - .05;
      ok &= std::abs(q(t, j) - (lo + hi) * .5) <= .98 * (hi - lo) * .5;
      double src = h.steps.contains(region(model.joint_names[j]))
                       ? h.steps.at(region(model.joint_names[j]))[t]
                       : max_src;
      jump |= step > .5;
      un |= step > .5 && src < .25;
      if (t && step > max_step) {
        max_step = step;
        worst_t = t;
        worst_j = j;
      }
      if (T > 1 && std::isfinite(model.vel_limits[j])) {
        double v = std::abs(q(t ? t : 1, j) - q(t ? t - 1 : 0, j)) * fps;
        ok &= v <= .98 * model.vel_limits[j];
        if (t) {
          vel_ratio = std::max(vel_ratio, v / model.vel_limits[j]);
          vbad |= v > model.vel_limits[j];
        }
      }
    }
    jumps += jump;
    unexplained += un;
    near += n;
    feasible += ok;
    vel_viol += vbad;
    if (t && (q.row(t) - q.row(t - 1)).cwiseAbs().maxCoeff() > pi / 4) {
      ++step_frames;
      if (t - previous_hit > 5)
        starts.push_back(t);
      previous_hit = t;
    }
  }
  row["lit_jump_frames"] = double(jumps);
  row["lit_jump_frac"] = double(jumps) / T;
  row["lit_jump_unexplained_frames"] = double(unexplained);
  row["lit_jump_unexplained_frac"] = double(unexplained) / T;
  row["lit_jl_margin_frac"] = double(near) / T;
  row["lit_feasible_frac"] = double(feasible) / T;
  auto limits = [&](const Matrix &lim, const std::string &prefix) {
    double mx = 0;
    int count = 0, joint = 0;
    V per(q.cols(), 0);
    for (int t = 0; t < T; ++t) {
      bool bad = false;
      for (int j = 0; j < q.cols(); ++j) {
        double e = std::max(0., lim(j, 0) - q(t, j)) +
                   std::max(0., q(t, j) - lim(j, 1));
        per[j] = std::max(per[j], e);
        bad |= e > .001;
      }
      count += bad;
    }
    for (int j = 0; j < q.cols(); ++j)
      if (per[j] > mx) {
        mx = per[j];
        joint = j;
      }
    row[prefix + "frac"] = double(count) / T;
    row[prefix + "max_exceed_deg"] = mx * 180 / pi;
    if (prefix == "jl_")
      extra["jl_worst_joint"] =
          mx > .001 ? Json(model.joint_names[joint]) : Json(nullptr);
  };
  limits(model.limits, "jl_");
  limits(own, "jl_own_");
  row["jvel_rms"] = rms(diff(q, 1, fps));
  row["jacc_rms"] = rms(diff(q, 2, fps));
  row["jjerk_rms"] = rms(diff(q, 3, fps));
  row["root_lin_jerk_rms"] = magnitude_rms(diff(qpos.leftCols(3), 3, fps));
  Matrix omega(std::max(0, T - 1), 3);
  for (int t = 1; t < T; ++t) {
    Eigen::AngleAxisd aa(tr.pelvis_rot[t] * tr.pelvis_rot[t - 1].transpose());
    omega.row(t - 1) = (aa.axis() * aa.angle() * fps).transpose();
  }
  row["root_ang_jerk_rms"] = magnitude_rms(diff(omega, 2, fps));
  row["vel_limit_frac"] = T > 1 ? double(vel_viol) / (T - 1) : 0.;
  row["vel_limit_max_ratio"] = vel_ratio;
  row["jjerk_p999"] = percentile(values(diff(q, 3, fps).cwiseAbs()), 99.9);
  row["max_step_deg"] = std::max(0., max_step) * 180 / pi;
  row["step_events_per_min"] = starts.size() * fps * 60 / T;
  row["step_events"] = starts.size();
  row["step_frames"] = step_frames;
  extra["max_step"] = {
      {"frame", T > 1 ? Json(worst_t) : Json(nullptr)},
      {"deg", std::max(0., max_step) * 180 / pi},
      {"joint", T > 1 ? Json(model.joint_names[worst_j]) : Json(nullptr)}};
  extra["step_event_frames"] = starts;
  double hj = 0, rj = 0;
  for (auto &k : ees) {
    hj += diff(h.kp.at(k) * scale, 3, fps).squaredNorm();
    rj += diff(r.at(k), 3, fps).squaredNorm();
  }
  row["ee_jerk_ratio"] = hj > 0 ? std::sqrt(rj / hj) : nan;
  return {row, extra};
}
const std::vector<std::string> &summary_keys() {
  static const std::vector<std::string> keys = {"limb_err_mean_deg",
                                                "limb_err_p99_deg",
                                                "root_rot_err_deg",
                                                "heading_err_deg",
                                                "ee_err_m",
                                                "ee_hand_err_m",
                                                "ee_foot_err_m",
                                                "root_xy_shape_err_mean_m",
                                                "foot_pen_frac",
                                                "foot_pen_frac_2mm",
                                                "foot_pen_frac_3mm",
                                                "foot_pen_frac_5mm",
                                                "foot_pen_max_m",
                                                "body_pen_frac",
                                                "body_pen_frac_2mm",
                                                "body_pen_frac_5mm",
                                                "body_pen_max_m",
                                                "float_frac",
                                                "float_mean_m",
                                                "skate_human_mps",
                                                "skate_joint_mps",
                                                "self_coll_frac",
                                                "self_pen_max_m",
                                                "jl_frac",
                                                "jl_own_frac",
                                                "jjerk_rms",
                                                "jjerk_p999",
                                                "max_step_deg",
                                                "step_events",
                                                "ee_jerk_ratio",
                                                "vel_limit_frac",
                                                "bench_foot_pen_frac",
                                                "bench_foot_pen_frac_2mm",
                                                "bench_foot_pen_frac_5mm",
                                                "bench_foot_pen_max_m",
                                                "bench_body_pen_frac",
                                                "bench_body_pen_max_m",
                                                "bench_float_mean_m",
                                                "bench_self_coll_frac",
                                                "bench_self_pen_max_m",
                                                "foot_pen_frac_10mm",
                                                "body_pen_frac_10mm",
                                                "lit_ground_pen_frac",
                                                "lit_ground_pen_depth_m",
                                                "lit_self_pen_frac",
                                                "lit_self_pen_depth_m",
                                                "lit_jump_frames",
                                                "lit_jump_frac",
                                                "lit_jump_unexplained_frames",
                                                "lit_jump_unexplained_frac",
                                                "lit_jl_margin_frac",
                                                "lit_feasible_frac",
                                                "lit_mpjpe_m",
                                                "lit_g_mpjpe_m",
                                                "lit_fidelity_frac",
                                                "lit_fidelity_mean_frac"};
  return keys;
}
const std::set<std::string> max_keys = {"foot_pen_max_m",
                                        "body_pen_max_m",
                                        "self_pen_max_m",
                                        "max_step_deg",
                                        "jl_max_exceed_deg",
                                        "bench_foot_pen_max_m",
                                        "bench_body_pen_max_m",
                                        "bench_self_pen_max_m"},
                            sum_keys = {"step_events", "step_frames",
                                        "lit_jump_frames",
                                        "lit_jump_unexplained_frames"};
Json summarize(const Json &rows, bool weighted) {
  Json out = Json::object();
  for (auto &k : summary_keys()) {
    V v, w;
    for (auto &r : rows)
      if (r.contains(k) && r[k].is_number() &&
          std::isfinite(r[k].get<double>())) {
        v.push_back(r[k]);
        w.push_back(weighted ? r["n_frames"].get<double>() : 1);
      }
    double value = nan;
    if (!v.empty()) {
      if (max_keys.contains(k))
        value = *std::max_element(v.begin(), v.end());
      else if (sum_keys.contains(k))
        value = std::accumulate(v.begin(), v.end(), 0.);
      else
        value = std::inner_product(v.begin(), v.end(), w.begin(), 0.) /
                std::accumulate(w.begin(), w.end(), 0.);
    }
    out[k] = value;
  }
  return out;
}
std::string format_metric(const Json &j, const std::string &k) {
  if (!j.is_number() || !std::isfinite(j.get<double>()))
    return "n/a";
  double v = j;
  std::ostringstream s;
  auto fixed = [&](double x, int n, const char *unit = "") {
    s << std::fixed << std::setprecision(n) << x << unit;
  };
  std::string shortk = k.starts_with("bench_") ? k.substr(6) : k;
  if (k.ends_with("_frac") || k.find("_frac_") != k.npos)
    fixed(v * 100, 2, "%");
  else if (std::set<std::string>{"foot_pen_max_m", "body_pen_max_m",
                                 "self_pen_max_m", "lit_mpjpe_m",
                                 "lit_g_mpjpe_m"}
               .contains(shortk))
    fixed(v * 1000, 1, " mm");
  else if (k.ends_with("_m"))
    fixed(v * 100, 2, " cm");
  else if (k.ends_with("_mps"))
    fixed(v * 100, 1, " cm/s");
  else if (k.ends_with("_deg"))
    fixed(v, 2);
  else if (sum_keys.contains(k))
    s << int(v);
  else if (k.ends_with("_scale") || k.ends_with("_ratio"))
    fixed(v, 3);
  else
    s << std::setprecision(4) << v;
  return s.str();
}
} // namespace htmr::emr::eval
