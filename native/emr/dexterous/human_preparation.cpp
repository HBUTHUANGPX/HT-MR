#include "human_preparation.hpp"
#ifdef HTMR_HAND_INITIALIZER_ATEN
#include "hand_initialization.hpp"
#endif
#include "numpy_profile.hpp"
#include "schedule.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <fstream>
#include <numbers>
namespace htmr::emr {
namespace {
using V = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
const std::array<std::string, 5> fingers{"thumb", "index", "middle", "ring",
                                         "pinky"};
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
V norm(const V &v) { return v / std::max(v.norm(), 1e-12); }
std::pair<int, int> bounds(int r) {
  return r < 15 ? std::pair{1 + 4 * (r / 3) + r % 3, 2 + 4 * (r / 3) + r % 3}
                : std::pair{0, r == 17 ? 17 : 9};
}
V continuous(const Mat &R, const std::optional<V> &ref) {
  Eigen::Vector4d a;
  a << 1 + R(0, 0) + R(1, 1) + R(2, 2), 1 + R(0, 0) - R(1, 1) - R(2, 2),
      1 - R(0, 0) + R(1, 1) - R(2, 2), 1 - R(0, 0) - R(1, 1) + R(2, 2);
  for (int i = 0; i < 4; ++i)
    a[i] = a[i] > 0 ? std::sqrt(a[i]) : 0.;
  Eigen::Index best;
  a.maxCoeff(&best);
  Eigen::Vector4d q;
  if (best == 0)
    q << a[0] * a[0], R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1);
  else if (best == 1)
    q << R(2, 1) - R(1, 2), a[1] * a[1], R(1, 0) + R(0, 1), R(0, 2) + R(2, 0);
  else if (best == 2)
    q << R(0, 2) - R(2, 0), R(1, 0) + R(0, 1), a[2] * a[2], R(1, 2) + R(2, 1);
  else
    q << R(1, 0) - R(0, 1), R(2, 0) + R(0, 2), R(2, 1) + R(1, 2), a[3] * a[3];
  q /= 2 * std::max(a[best], .1);
  q /= q.norm();
  q /= q.norm();
  if (q[0] < 0)
    q = -q;
  double ns = q.tail<3>().squaredNorm(), n = std::sqrt(ns < 1e-6 ? 1. : ns),
         safe = std::max(q[0], .5);
  double scale = ns < 1e-6 ? (2 / safe) * (1 - ns / (3 * safe * safe))
                           : 2 * std::atan2(n, q[0]) / n;
  V w = scale * q.tail<3>();
  if (ref) {
    double t = w.norm();
    if (t > 1e-9) {
      V u = w / t;
      w = u *
          (t + 2 * std::numbers::pi *
                   std::nearbyint((u.dot(*ref) - t) / (2 * std::numbers::pi)));
    } else {
      double r = ref->norm(), k = std::nearbyint(r / (2 * std::numbers::pi));
      if (k != 0)
        w = (2 * std::numbers::pi * k / r) * (*ref);
    }
  }
  return w;
}
} // namespace
HandPreparationOptions::HandPreparationOptions() {
  auto &c = sequence.solve.cost;
  c.w_c = 40.;
  c.w_fix = 2.5;
  c.lam = 2.;
  c.r_mm = 10.;
  c.w_tip = 3.;
  c.w_n = 60.;
  c.w_b = 20.;
  c.w_t = std::sqrt(125.);
  c.w_omega = 10.;
  c.w_theta = .1;
  c.w_self = 1.5;
  c.m_mm = 6.;
  c.eps_mm = 2.;
  c.delta_max_mm = 3.;
  sequence.solve.lazy_merit = false;
}
HumanHandKeypointMap smplx_hand_keypoint_map(const std::string &side,
                                             const std::array<int, 5> &tips) {
  need(side == "right" || side == "left", "invalid hand side");
  HumanHandKeypointMap map;
  map.joints[0] = side + "_wrist";
  for (int f = 0; f < 5; ++f) {
    for (int j = 0; j < 3; ++j)
      map.joints[1 + 4 * f + j] =
          side + "_" + fingers[f] + std::to_string(j + 1);
    map.keypoint_vertices[4 + 4 * f] = tips[f];
  }
  return map;
}
PreparedHumanHand prepare_human_hand(const HumanMotion &m, HumanHandSurface s,
                                     const HumanHandKeypointMap &map,
                                     const std::string &side) {
  m.validate();
  need(side == "right" || side == "left", "invalid hand side");
  const int T = m.num_frames(), N = s.regions.size();
  need(T > 0 && N > 0 && int(s.vertices.size()) == T,
       "HumanMotion needs matching raw hand surface");
  for (auto &p : s.vertices) {
    need(int(p.size()) == N, "hand surface vertex count");
    for (auto &v : p)
      need(v.allFinite(), "nonfinite hand surface");
  }
  for (int r : s.regions)
    need(r >= 0 && r < 18, "invalid hand region label");
  for (auto &f : s.faces)
    for (int k = 0; k < 3; ++k)
      need(f[k] >= 0 && f[k] < N, "invalid hand face index");
  if (s.palmar)
    need(int(s.palmar->size()) == N, "palmar mask size");
  std::array<int, 21> ji;
  for (int k = 0; k < 21; ++k) {
    ji[k] = -1;
    if (!map.joints[k].empty())
      ji[k] = m.index(map.joints[k]);
    else
      need(map.keypoint_vertices[k] >= 0 && map.keypoint_vertices[k] < N,
           "missing hand keypoint: supply joint or raw surface vertex (tips "
           "cannot be extrapolated)");
  }
  if (s.normals.empty()) {
    need(!s.faces.empty(), "raw surface without normals needs triangle faces");
    s.normals.resize(T, HandPoints(N, V::Zero()));
    for (int t = 0; t < T; ++t) {
      for (auto &f : s.faces) {
        V n = (s.vertices[t][f[1]] - s.vertices[t][f[0]])
                  .cross(s.vertices[t][f[2]] - s.vertices[t][f[0]]);
        for (int k = 0; k < 3; ++k)
          s.normals[t][f[k]] += n;
      }
      for (auto &n : s.normals[t])
        n = norm(n);
    }
  }
  need(int(s.normals.size()) == T, "normal frame count");
  for (auto &ns : s.normals) {
    need(int(ns.size()) == N, "normal vertex count");
    for (auto &n : ns)
      need(n.allFinite(), "nonfinite normals");
  }
  PreparedHumanHand out;
  out.side = side;
  out.fps = m.fps;
  out.surface = std::move(s);
  out.frames.resize(T);
  const auto &surf = out.surface;
  const double sign = side == "right" ? 1. : -1.;
  for (int t = 0; t < T; ++t) {
    auto &f = out.frames[t];
    for (int k = 0; k < 21; ++k)
      f.keypoints[k] = ji[k] >= 0
                           ? m.positions[t * m.joint_names.size() + ji[k]]
                           : surf.vertices[t][map.keypoint_vertices[k]];
    V forward = norm(f.keypoints[9] - f.keypoints[0]),
      a = f.keypoints[17] - f.keypoints[5];
    a = norm(a - a.dot(forward) * forward);
    f.palm.col(0) = forward;
    f.palm.col(1) = a;
    f.palm.col(2) = forward.cross(a);
    for (int finger = 0; finger < 5; ++finger)
      for (int k = 0; k < 4; ++k)
        f.bones[4 * finger + k] = norm(f.keypoints[1 + 4 * finger + k] -
                                       f.keypoints[k ? 4 * finger + k : 0]);
    for (int r = 0; r < 18; ++r) {
      auto [a0, b] = bounds(r);
      f.axes[r] = norm(f.keypoints[b] - f.keypoints[a0]);
      V fallback = r < 15 ? V(norm(sign * (-a).cross(f.axes[r])))
                          : V(sign * f.palm.col(2));
      f.palmar[r] = fallback;
      if (surf.palmar && r < 15) {
        V mean = V::Zero();
        for (int v = 0; v < N; ++v)
          if (surf.regions[v] == r && (*surf.palmar)[v])
            mean += surf.normals[t][v];
        V ortho = mean - mean.dot(f.axes[r]) * f.axes[r];
        if (ortho.norm() > 1e-9)
          f.palmar[r] = norm(ortho);
      }
    }
  }
  // Preserve a model's flat-rest binding (MANO reference_labels). Raw surfaces
  // without that binding derive it from frame zero. Normal neighbourhoods
  // always use frame zero, as HumanHandSequence._pad_weights does.
  std::array<int, 5> apex;
  std::array<std::vector<int>, 5> near;
  for (int f = 0; f < 5; ++f) {
    int r = 3 * f + 2;
    std::vector<int> ids, cand;
    double lo = INFINITY, hi = -INFINITY;
    for (int v = 0; v < N; ++v)
      if (surf.regions[v] == r) {
        ids.push_back(v);
        double x = surf.vertices[0][v].dot(out.frames[0].axes[r]);
        lo = std::min(lo, x);
        hi = std::max(hi, x);
      }
    need(!ids.empty(), "distal region has no vertices");
    if (surf.apex_vertices) {
      apex[f] = (*surf.apex_vertices)[f];
      need(apex[f] >= 0 && apex[f] < N, "invalid fixed hand apex vertex");
    } else {
      for (int v : ids)
        if (surf.vertices[0][v].dot(out.frames[0].axes[r]) >=
                hi - (2. / 3) * (hi - lo) &&
            (!surf.palmar || (*surf.palmar)[v]))
          cand.push_back(v);
      if (cand.empty())
        for (int v : ids)
          if (surf.vertices[0][v].dot(out.frames[0].axes[r]) >=
              hi - (2. / 3) * (hi - lo))
            cand.push_back(v);
      double height = -INFINITY;
      for (int v : cand)
        height =
            std::max(height, surf.vertices[0][v].dot(out.frames[0].palmar[r]));
      V center = V::Zero();
      std::vector<int> plateau;
      for (int v : cand)
        if (surf.vertices[0][v].dot(out.frames[0].palmar[r]) >= height - .001) {
          plateau.push_back(v);
          center += surf.vertices[0][v];
        }
      center /= plateau.size();
      double best = INFINITY;
      for (int v : plateau) {
        double d = (surf.vertices[0][v] - center).norm();
        if (d < best) {
          best = d;
          apex[f] = v;
        }
      }
    }
    for (int v : ids)
      if ((!surf.palmar || (*surf.palmar)[v]) &&
          (surf.vertices[0][v] - surf.vertices[0][apex[f]]).norm() <= .003)
        near[f].push_back(v);
    if (std::find(near[f].begin(), near[f].end(), apex[f]) == near[f].end())
      near[f].push_back(apex[f]);
    std::sort(near[f].begin(), near[f].end());
    for (int t = 0; t < T; ++t) {
      auto &h = out.frames[t];
      h.apex[f] = surf.vertices[t][apex[f]];
      V n = V::Zero();
      for (int v : near[f])
        n += surf.normals[t][v];
      h.pad_normal[f] = norm(n);
    }
  }
  out.surface.apex_vertices = apex;
  return out;
}
HandThumbMap load_hand_thumb_map(const std::filesystem::path &path) {
  std::ifstream f(path);
  need(bool(f), "cannot open thumb map JSON");
  auto j = umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
  auto field = [&](const char *k) -> const umr::Value & {
    auto *v = j.find(k);
    need(v, "missing thumb map field");
    return *v;
  };
  auto number = [](const umr::Value &v) {
    return v.kind == umr::Value::Kind::Integer ? std::stod(v.text) : v.real;
  };
  HandThumbMap out;
  auto &a = field("A");
  out.A.resize(a.items.size(), 12);
  for (int i = 0; i < out.A.rows(); ++i) {
    need(a.items[i].items.size() == 12, "thumb map needs twelve features");
    for (int k = 0; k < 12; ++k)
      out.A(i, k) = number(a.items[i].items[k]);
  }
  auto &b = field("b");
  out.b.resize(b.items.size());
  for (int i = 0; i < out.b.size(); ++i)
    out.b[i] = number(b.items[i]);
  for (auto &v : field("joint_names").items)
    out.joints.push_back(v.text);
  need(out.A.rows() == out.b.size() && out.b.size() == int(out.joints.size()) &&
           out.A.allFinite() && out.b.allFinite(),
       "invalid thumb map shapes/values");
  if (auto *meta = j.find("meta")) {
    auto *lo = meta->find("x_min");
    auto *hi = meta->find("x_max");
    if (lo && hi) {
      need(lo->items.size() == 12 && hi->items.size() == 12,
           "thumb map domain size");
      out.feature_min = Eigen::VectorXd(12);
      out.feature_max = Eigen::VectorXd(12);
      for (int k = 0; k < 12; ++k) {
        (*out.feature_min)[k] = number(lo->items[k]);
        (*out.feature_max)[k] = number(hi->items[k]);
      }
    }
  }
  return out;
}
HandPreparedClip
prepare_hand_clip(const HandProductionGeometry &g,
                  const DexterousHandModel &model,
                  const PreparedHumanHand &human, const HandAnchors &anchors,
                  const HandThumbMap &thumb, const HandPreparationOptions &o,
                  const std::vector<DexterousHandFrame> &objects,
                  const Eigen::MatrixXd* initial_override) {
  int T = human.frames.size(), F = g.solver.pads.size(),
      N = model.robot().nv() - 6;
  need(T > 0 && int(anchors.size()) == T &&
           (objects.empty() || int(objects.size()) == T),
       "clip frame counts");
  need(!initial_override || (initial_override->rows() == T &&
       initial_override->cols() == N + 6 && initial_override->allFinite()),
       "initial override must be finite [frames, robot nv]");
  need(human.side == g.spec.side, "human/robot hand side mismatch");
  need(thumb.joints == g.spec.fingers[0].joints,
       "thumb map joint order differs from robot");
  need(thumb.A.rows() == int(thumb.joints.size()) && thumb.A.cols() == 12 &&
           thumb.b.size() == thumb.A.rows(),
       "thumb map dimensions");
  auto joint = [&](const std::string &name) {
    auto it = std::find(g.solver.joint_names.begin(),
                        g.solver.joint_names.end(), name);
    need(it != g.solver.joint_names.end(), "unknown initializer joint");
    return int(it - g.solver.joint_names.begin());
  };
  HandPreparedClip out;
  out.inputs.resize(T);
  out.thumb_in_domain.resize(T, true);
  Eigen::MatrixXd initial(T, 6 + N);
  std::optional<V> previous;
  Eigen::ArrayXX<bool> active(T, F);
  // Original thumb map applies one T-by-12 GEMM, not one GEMV per frame.
  Eigen::MatrixXd all_features(T, 12);
  std::vector<Mat> rotations;
  const bool production_float = o.initializer_profile == HandInitializerProfile::ProductionFloat32;
  auto initializer_atan2 = [&](double y, double x) {
#ifdef HTMR_HAND_INITIALIZER_ATEN
    if (production_float) return hand_initializer_atan2(y, x);
#endif
    return std::atan2(y, x);
  };
  Mat rest_palm = g.rest_palm;
  Eigen::VectorXd lower = model.robot().lower_limits(), upper = model.robot().upper_limits();
  if (production_float) {
#ifdef HTMR_HAND_INITIALIZER_ATEN
    rest_palm = hand_initializer_float_palm(g, model);
    lower = lower.cast<float>().cast<double>();
    upper = upper.cast<float>().cast<double>();
#else
    throw std::runtime_error("production float32 hand initialization requires ATen");
#endif
  }
  for (int t = 0; t < T; ++t) {
    const auto &h = human.frames[t];
    Mat R = hand_numpy::matmul3(h.palm, rest_palm.transpose());
    rotations.push_back(R);
    for (int k = 0; k < 4; ++k) {
      V v = k < 3 ? h.bones[k + 1] : h.pad_normal[0];
      for (int j = 0; j < 3; ++j)
        all_features(t, 3 * k + j) =
            (R(0, j) * v[0] + R(1, j) * v[1]) + R(2, j) * v[2];
    }
  }
  Eigen::MatrixXd all_thumb =
      hand_numpy::matmul(all_features, thumb.A.transpose());
  for (int t = 0; t < T; ++t)
    all_thumb.row(t) += thumb.b.transpose();
  Eigen::MatrixXd production_omega;
#ifdef HTMR_HAND_INITIALIZER_ATEN
  if (production_float) production_omega = hand_initializer_axis_angles(rotations);
#endif
  for (int t = 0; t < T; ++t) {
    const auto &h = human.frames[t];
    auto &in = out.inputs[t];
    Mat R = rotations[t];
    V omega = continuous(R, previous);
    if (production_float) omega = production_omega.row(t).transpose();
    previous = omega;
    Eigen::VectorXd theta = Eigen::VectorXd::Zero(N);
    for (int f = 1; f < 5; ++f) {
      for (int k = 0; k < 3; ++k) {
        double flex = hand_numpy::acos(std::clamp(
            h.bones[4 * f + k].dot(h.bones[4 * f + k + 1]), -1., 1.));
        if (k == 0 && !o.literal_mcp) {
          V p = (human.side == "right" ? 1. : -1.) * h.palm.col(2);
          auto phi = [&](const V &v) {
            return initializer_atan2(v.dot(p), v.dot(h.palm.col(0)));
          };
          flex = phi(h.bones[4 * f + 1]) - phi(h.bones[4 * f]);
        }
        theta[joint(g.spec.fingers[f].flexion[k])] =
            o.flexion_gain * g.spec.flexion_sign * flex;
      }
      double angle;
      if (o.literal_mcp) {
        V n = h.palm.col(2), mid = h.bones[9] - h.bones[9].dot(n) * n,
          e = h.bones[4 * f + 1] - h.bones[4 * f + 1].dot(n) * n;
        angle = initializer_atan2(e.cross(mid).dot(n), e.dot(mid));
      } else
        angle = f == 2
                    ? 0
                    : hand_numpy::asin(
                          std::clamp(h.bones[9].dot(h.palm.col(1)), -1., 1.)) -
                          hand_numpy::asin(std::clamp(
                              h.bones[4 * f + 1].dot(h.palm.col(1)), -1., 1.));
      need(g.spec.fingers[f].abduction.size() == 1,
           "one long-finger abduction joint required");
      theta[joint(g.spec.fingers[f].abduction[0])] =
          g.abduction_sign[f] * angle;
    }
    Eigen::VectorXd feature = all_features.row(t).transpose();
    Eigen::VectorXd th = all_thumb.row(t).transpose();
    for (int k = 0; k < th.size(); ++k)
      theta[joint(thumb.joints[k])] = th[k];
    if (thumb.feature_min && thumb.feature_max)
      out.thumb_in_domain[t] =
          ((feature.array() >= thumb.feature_min->array() - .05) &&
           (feature.array() <= thumb.feature_max->array() + .05))
              .all();
    theta = theta.cwiseMax(lower).cwiseMin(upper);
    in.initial_q.resize(N + 6);
    in.initial_q << V::Zero(), omega, theta;
    if (!production_float) {
    // The initializer is a Torch consumer. Keep its Rodrigues and unfused
    // matrix products local; shared RobotKinematics also serves JAX consumers.
    RobotPose poses;model.robot().initialize_pose(poses);
    poses.links[model.robot().root_link()] = Eigen::Matrix4d::Identity();
    auto prod = [](const Eigen::Matrix4d &a, const Eigen::Matrix4d &b) {
      Eigen::Matrix4d c;
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
          double v = 0.;
          for (int k = 0; k < 4; ++k)
            v += a(i, k) * b(k, j);
          c(i, j) = v;
        }
      return c;
    };
    for (const auto &joint : model.robot().joints()) {
      Eigen::Matrix4d motion = Eigen::Matrix4d::Identity();
      if (joint.type == RobotJoint::Revolute) {
        V w = joint.axis * joint.coordinate(theta);
        double ss = (w[0] * w[0] + w[1] * w[1]) + w[2] * w[2];
        double tt = std::sqrt(ss < 1e-6 ? 1. : ss);
        double a =
            ss < 1e-6 ? 1. - ss / 6. + ss * ss / 120. : std::sin(tt) / tt;
        double b = ss < 1e-6 ? .5 - ss / 24. + ss * ss / 720.
                             : (1. - std::cos(tt)) / (ss < 1e-6 ? 1. : ss);
        Mat K;
        K << 0., -w[2], w[1], w[2], 0., -w[0], -w[1], w[0], 0.;
        Mat KK;
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) {
            double v = 0.;
            for (int k = 0; k < 3; ++k)
              v += K(i, k) * K(k, j);
            KK(i, j) = v;
          }
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            motion(i, j) = ((i == j ? 1. : 0.) + a * K(i, j)) + b * KK(i, j);
      } else if (joint.type == RobotJoint::Prismatic)
        motion.topRightCorner<3, 1>() = joint.axis * joint.coordinate(theta);
      poses.links[joint.child] =
          prod(poses.links.at(joint.parent), prod(joint.origin, motion));
    }
    V mean = V::Zero(), tips = V::Zero();
    for (int f = 0; f < 5; ++f) {
      auto &tip = g.solver.tips[f];
      auto &P = poses.links.at(g.solver.link_names[tip.link]);
      V ap;
      for (int i = 0; i < 3; ++i)
        ap[i] = ((P(i, 0) * tip.apex[0] + P(i, 1) * tip.apex[1]) +
                 P(i, 2) * tip.apex[2]) +
                P(i, 3);
      mean += ap;
      tips += h.keypoints[4 + 4 * f];
    }
    // NumPy einsum("tij,tj->ti") pairs lanes 0 and 2 before lane 1.
    V av = mean / 5., rv;
    for (int i = 0; i < 3; ++i)
      rv[i] = (R(i, 0) * av[0] + R(i, 2) * av[2]) + R(i, 1) * av[1];
    in.initial_q << tips / 5. - rv, omega, theta;
    }
    initial.row(t) = in.initial_q;
    if (!objects.empty())
      in.frame = objects[t];
    else {
      in.frame.object_planes = {{{0, 0, 0}, 1}};
      in.frame.object_parts = Eigen::VectorXd::Ones(1);
      in.frame.targets.has_object = 0;
    }
    auto &fr = in.frame;
    auto &rows = fr.targets;
    rows.pads.resize(F);
    fr.psi.assign(F, V::Zero());
    rows.tips.resize(5);
    rows.bones.resize(15);
    fr.style_pads.resize(15);
    rows.prior_joint_weight = Eigen::VectorXd::Zero(N);
    rows.previous_q = rows.prior_q = Eigen::VectorXd::Zero(N + 6);
    std::vector<double> force(F, 0), sumw(F, 0), fraction(F, 0),
        gate(F, -INFINITY);
    std::vector<bool> act(F, false);
    std::vector<int> kind(F, 3);
    for (int r = 0; r < 18; ++r) {
      int p = g.region_pad[r];
      if (p < 0)
        continue;
      if (r < 15)
        kind[p] = kind[p] == 3 ? r % 3 : std::max(kind[p], r % 3);
      auto &a = anchors[t][r];
      need(a.point.allFinite() && a.direction.allFinite() &&
               std::isfinite(a.force) && a.force >= 0,
           "invalid region anchor");
      if (a.active) {
        need(a.direction.norm() >= 1e-9, "active anchor needs push direction");
        act[p] = true;
        force[p] += a.force;
      }
    }
    for (auto &p : rows.pads) {
      p.anchor = p.direction = p.previous = V::Zero();
      p.active = 0;
      p.rho = p.alpha = 0;
      p.previous_valid = 0;
      p.orient_gate = 0;
    }
    for (int r = 0; r < 18; ++r) {
      int p = g.region_pad[r];
      const auto &a = anchors[t][r];
      if (p < 0 || !a.active)
        continue;
      double w = force[p] > 0 ? a.force : 1;
      sumw[p] += w;
      rows.pads[p].anchor += w * a.point;
      rows.pads[p].direction += w * norm(a.direction);
      auto [j0, j1] = bounds(r);
      V seg = h.keypoints[j1] - h.keypoints[j0];
      fraction[p] += w * std::clamp((a.point - h.keypoints[j0]).dot(seg) /
                                        std::max(seg.squaredNorm(), 1e-18),
                                    0., 1.);
      V z = norm(h.palmar[r] - h.palmar[r].dot(h.axes[r]) * h.axes[r]);
      gate[p] = std::max(gate[p], norm(a.direction).dot(z));
    }
    double fmax = *std::max_element(force.begin(), force.end());
    for (int p = 0; p < F; ++p) {
      active(t, p) = act[p];
      auto &pad = rows.pads[p];
      pad.active = act[p];
      pad.orient_gate =
          o.orientation_gate
              ? std::clamp(
                    (gate[p] - o.orientation_low) /
                        std::max(o.orientation_high - o.orientation_low, 1e-9),
                    0., 1.)
              : 1.;
      if (!act[p])
        continue;
      pad.anchor /= sumw[p];
      double length = pad.direction.norm();
      pad.direction /= length > 0 ? length : 1.;
      pad.rho = 1 + o.rho_gain * (fmax > 0 ? force[p] / fmax : 0);
      pad.alpha = o.alpha[kind[p]];
      double u = fraction[p] / sumw[p];
      auto &line = g.centerlines.at(p);
      double z = std::clamp(u, 0., 1.) * (line.size() - 1);
      int j = std::min(int(std::floor(z)), int(line.size()) - 2);
      double a = z - j;
      fr.psi[p] = line[j] + a * (line[j + 1] - line[j]);
    }
    for (int f = 0; f < 5; ++f) {
      rows.tips[f].target_apex = h.apex[f];
      rows.tips[f].target_normal = h.pad_normal[f];
      rows.tips[f].weight = 1;
    }
    for (int r = 0; r < 15; ++r) {
      int p = g.region_pad[r];
      fr.style_pads[r] = std::max(p, 0);
      rows.bones[r].target = h.axes[r];
      rows.bones[r].weight = p >= 0 ? 1 : 0;
    }
  }
  if (production_float) {
#ifdef HTMR_HAND_INITIALIZER_ATEN
    const Eigen::MatrixXd apex = hand_initializer_float_apex(g, model, initial.rightCols(N));
    for (int t = 0; t < T; ++t) {
      V mean = V::Zero(), tips = V::Zero();
      for (int f = 0; f < 5; ++f) {
        mean += apex.block<1,3>(t,3*f).transpose();
        tips += human.frames[t].keypoints[4+4*f];
      }
      V av = mean / 5., rv;
      const Mat& R = rotations[t];
      for (int i = 0; i < 3; ++i)
        rv[i] = (R(i,0)*av[0]+R(i,2)*av[2])+R(i,1)*av[1];
      out.inputs[t].initial_q.head<3>() = tips / 5. - rv;
      initial.row(t) = out.inputs[t].initial_q;
    }
#endif
  }
  if (initial_override) {
    initial = *initial_override;
    for (int t = 0; t < T; ++t)
      out.inputs[t].initial_q = initial.row(t).transpose();
  }
  auto prior = dexterous_prior_scale(initial, o.sequence.translation_cap,
                                     o.adapt_low, o.adapt_high);
  auto caps =
      dexterous_follow_cap(initial, o.sequence.translation_cap, o.follow_cap);
  auto free = dexterous_free_weight(active, o.free_ramp);
  for (int t = 0; t < T; ++t) {
    auto &in = out.inputs[t];
    in.previous_initial_q = t ? out.inputs[t - 1].initial_q : in.initial_q;
    in.prior_scale = prior[t];
    in.translation_cap = caps[t];
    in.free_weight = free[t];
    in.contact_joint_weight =
        Eigen::VectorXd::Constant(N, o.sequence.contact_wj);
  }
  return out;
}
} // namespace htmr::emr
