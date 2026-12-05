#include "umr/frame.hpp"
#include "umr/numerics.hpp"
#include "umr/normal_backend.hpp"
#include "umr/profile.hpp"
#include "umr/sort.hpp"
#include "source_sort_numpy126.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>
namespace umr {
namespace {

double clipped(double x, double lo, double hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}
std::vector<int> active_ground(const FrameInput &in, const FrameOptions &o,
                               bool anchor) {
  std::vector<int> active;
  if (!in.ground_distances)
    return active;
  auto &target = *in.ground_distances;
  auto &rank = in.ground_weights ? *in.ground_weights : target;
  for (int id : in.selected)
    if (id >= 0 && static_cast<size_t>(id) < target.size() &&
        (anchor ? std::abs(target[id]) <= 1e-8
                : target[id] <= o.ground_contact_threshold))
      active.push_back(id);
  if (o.ground_contact_maximum > 0 &&
      active.size() > static_cast<size_t>(o.ground_contact_maximum)) {
    std::vector<double> values;
    for (int id : active)
      values.push_back(rank[id]);
    auto order = source_numpy126_argsort(values);
    std::vector<int> chosen;
    for (int i = 0; i < o.ground_contact_maximum; ++i)
      chosen.push_back(active[order[i]]);
    return chosen;
  }
  return active;
}
// NumPy's contiguous double pairwise add reduction (block size 128).
double pairwise(const double *a, size_t n) {
  if (n < 8) {
    double r = -0.;
    for (size_t i = 0; i < n; ++i)
      r += a[i];
    return r;
  }
  if (n <= 128) {
    double r[8];
    std::copy(a, a + 8, r);
    size_t i = 8;
    for (; i < n - (n % 8); i += 8)
      for (int j = 0; j < 8; ++j)
        r[j] += a[i + j];
    double result =
        ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; ++i)
      result += a[i];
    return result;
  }
  size_t split = n / 2;
  split -= split % 8;
  return pairwise(a, split) + pairwise(a + split, n - split);
}
void set_qpos(const mjModel *m, mjData *d, const std::vector<double> &q) {
  if (q.size() != static_cast<size_t>(m->nq))
    throw std::invalid_argument("qpos size mismatch");
  std::copy(q.begin(), q.end(), d->qpos);
  mj_forward(m, d);
}
} // namespace
FrameResult solve_frame(mjModel *m, mjData *d, const SlotTemplate &t,
                        const FrameInput &in, const FrameOptions &o,
                        std::map<int, Vec3> &anchors,
                        const CollisionCache *self_cache,
                        const CollisionCache *ground_cache, bool trace,
                        ObjectCollisionCache *object_cache,
                        SlotKinematics *kinematics_scratch) {
  ProfileStage profile("solve_frames");
  // Exclusive frame phases. qp_step_total and its children are reported by
  // solve_qp_step itself while this phase timer is suspended.
  std::optional<ProfileStage> phase;
  auto next_phase = [&](const char *name) {
    phase.reset();
    phase.emplace(name);
  };
  next_phase("frame_setup");
  FrameResult result;
  result.qpos = in.qpos;
  auto &q = result.qpos;
  if (in.ground_distances && in.ground_distances->size() != t.geom_ids.size())
    throw std::invalid_argument("Ground contact slot count mismatch");
  if (in.ground_weights && in.ground_distances &&
      in.ground_weights->size() != in.ground_distances->size())
    throw std::invalid_argument("Ground contact weight count mismatch");
  auto anchor_ids =
      o.anchor_cost > 0 ? active_ground(in, o, true) : std::vector<int>{};
  std::set<int> anchor_set(anchor_ids.begin(), anchor_ids.end());
  for (auto it = anchors.begin(); it != anchors.end();)
    if (!anchor_set.contains(it->first))
      it = anchors.erase(it);
    else
      ++it;
  std::vector<int> missing;
  for (int id : anchor_ids)
    if (!anchors.contains(id))
      missing.push_back(id);
  if (!missing.empty()) {
    set_qpos(m, d, q);
    auto points = template_world(d, t, missing);
    for (size_t i = 0; i < missing.size(); ++i)
      anchors[missing[i]] = {points[i][0], points[i][1], 0.};
  }
  auto ground_ids = o.ground_cost > 0 && o.ground_contact_threshold >= 0
                        ? active_ground(in, o, false)
                        : std::vector<int>{};
  auto strength = [&](int id) {
    auto &weights =
        in.ground_weights ? *in.ground_weights : *in.ground_distances;
    return clipped((o.ground_contact_threshold - weights.at(id)) /
                       std::max(o.ground_contact_threshold, 1e-8),
                   .05, 1.);
  };
  std::vector<int> root_t, root_r, local;
  for (int j = 0; j < m->njnt; ++j)
    if (m->jnt_type[j] == mjJNT_FREE) {
      for (int k = 0; k < 3; ++k) {
        root_t.push_back(m->jnt_dofadr[j] + k);
        root_r.push_back(m->jnt_dofadr[j] + 3 + k);
      }
      break;
    }
  for (int i = 0; i < m->nv; ++i)
    if (std::find(root_t.begin(), root_t.end(), i) == root_t.end() &&
        std::find(root_r.begin(), root_r.end(), i) == root_r.end())
      local.push_back(i);
  std::optional<SlotKinematics> local_cache;
  if (!kinematics_scratch) {
    local_cache.emplace(m, d, t, o.legacy_geometry);
    kinematics_scratch = &*local_cache;
  }
  if (!kinematics_scratch->matches(m, d, t, o.legacy_geometry))
    throw std::invalid_argument("kinematics scratch context mismatch");
  auto &cache = *kinematics_scratch;
  for (int iteration = 0; iteration < std::max(1, o.iterations); ++iteration) {
    if (o.check_cancelled)
      (*o.check_cancelled)();
    next_phase("frame_fk_slot_setup");
    set_qpos(m, d, q);
    cache.reset();
    if (o.legacy_geometry)
      cache.ensure(in.selected);
    QpStepInput qp;
    qp.legacy_core = o.legacy_core;
    qp.variables = m->nv;
    qp.damping = o.damping;
    auto append = [&](const std::vector<double> &jac,
                      const std::vector<double> &res, double weight) {
      for (double x : jac)
        qp.jacobian.push_back(weight * x);
      for (double x : res)
        qp.residual.push_back(weight * x);
    };
    auto vec_res = [](const Vec3 &a, const Vec3 &b) {
      return std::vector<double>{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    };
    next_phase("frame_surface_rows");
    auto points = cache.points(in.selected);
    for (size_t i = 0; i < in.selected.size(); ++i) {
      int id = in.selected[i];
      double cost = static_cast<size_t>(id) < in.point_costs.size()
                        ? in.point_costs[id]
                        : 0.;
      if (o.legacy_geometry ? !(cost > 0) : cost <= 0)
        continue;
      append(cache.jacobians(id).first, vec_res(points[i], in.source.at(id)),
             std::sqrt(cost));
    }
    if (in.normals && in.normal_costs) {
      auto &targets = in.normal_targets ? *in.normal_targets : *in.normals;
      if (targets.size() != in.normals->size())
        throw std::invalid_argument(
            "Surface normal target slot count mismatch");
      auto normals = cache.normals(in.selected);
      if (normal_jacobian_backend()) {
        std::vector<int> normal_ids;
        for (int id : in.selected) {
          const double cost = static_cast<size_t>(id) < in.normal_costs->size()
                                  ? (*in.normal_costs)[id] : 0.;
          if (o.legacy_geometry ? cost > 0 : !(cost <= 0)) normal_ids.push_back(id);
        }
        cache.prefetch_normal_jacobians(normal_ids);
      }
      for (size_t i = 0; i < in.selected.size(); ++i) {
        int id = in.selected[i];
        double cost = static_cast<size_t>(id) < in.normal_costs->size()
                          ? (*in.normal_costs)[id]
                          : 0.;
        if (o.legacy_geometry ? !(cost > 0) : cost <= 0)
          continue;
        auto target = targets.at(id);
        double divisor =
            std::max(o.legacy_geometry ? legacy_target_norm3(target.data())
                                       : norm3(target.data()),
                     1e-12);
        for (auto &x : target)
          x /= divisor;
        append(cache.normal_jacobian(id), vec_res(normals[i], target),
               std::sqrt(cost));
      }
    }
    next_phase("frame_self_contact_rows");
    if (o.self_contact_cost > 0 && in.self_contact) {
      auto &contact = *in.self_contact;
      if (contact.pairs.size() != contact.distances.size() ||
          contact.weights.size() != contact.distances.size())
        throw std::invalid_argument("Self-contact pair count mismatch");
      std::set<int> unique;
      for (auto pair : contact.pairs) {
        unique.insert(pair[0]);
        unique.insert(pair[1]);
      }
      cache.points(std::vector<int>(unique.begin(), unique.end()));
      struct Active {
        int a, b;
        Vec3 direction;
        double scale, residual;
      };
      std::vector<Active> active;
      std::set<int> jac_ids;
      for (size_t i = 0; i < contact.pairs.size(); ++i) {
        auto [a, b] = contact.pairs[i];
        Vec3 delta;
        for (int k = 0; k < 3; ++k)
          delta[k] = cache.point(a)[k] - cache.point(b)[k];
        double dist = row_norm3(delta.data()),
               scale = std::sqrt(o.self_contact_cost) *
                       std::sqrt(std::max(contact.weights[i], 0.));
        if (!(scale > 0 && dist < contact.distances[i]))
          continue;
        double divisor = dist;
        if (!(dist > 1e-12)) {
          for (int k = 0; k < 3; ++k)
            delta[k] = in.source.at(a)[k] - in.source.at(b)[k];
          divisor = std::max(row_norm3(delta.data()), 1e-12);
        }
        for (auto &x : delta)
          x /= divisor;
        active.push_back(
            {a, b, delta, scale, scale * (dist - contact.distances[i])});
        jac_ids.insert(a);
        jac_ids.insert(b);
      }
      for (int id : jac_ids)
        cache.jacobians(id);
      for (auto &v : active) {
        auto &ja = cache.jacobians(v.a).first;
        auto &jb = cache.jacobians(v.b).first;
        for (int j = 0; j < m->nv; ++j) {
          double value = 0.;
          for (int k = 0; k < 3; ++k)
            value += v.direction[k] * (ja[k * m->nv + j] - jb[k * m->nv + j]);
          qp.jacobian.push_back(v.scale * value);
        }
        qp.residual.push_back(v.residual);
      }
    }
    next_phase("frame_ground_contact_rows");
    auto gp = cache.points(ground_ids);
    for (size_t i = 0; i < ground_ids.size(); ++i) {
      int id = ground_ids[i];
      auto &jac = cache.jacobians(id).first;
      append(std::vector<double>(jac.begin() + 2 * m->nv, jac.end()),
             {gp[i][2] - in.ground_distances->at(id)},
             o.ground_cost * strength(id));
    }
    auto ap = cache.points(anchor_ids);
    for (size_t i = 0; i < anchor_ids.size(); ++i) {
      int id = anchor_ids[i];
      if (anchors.contains(id))
        append(cache.jacobians(id).first, vec_res(ap[i], anchors.at(id)),
               o.anchor_cost * strength(id));
    }
    next_phase("frame_object_contact_rows");
    if (o.object_cost > 0 && o.object_threshold >= 0 && in.object_contact) {
      auto &contact = *in.object_contact;
      if (contact.distances.size() != t.geom_ids.size())
        throw std::invalid_argument("Object contact slot count mismatch");
      std::vector<int> active;
      for (size_t i = 0; i < contact.distances.size(); ++i)
        if (contact.distances[i] <= o.object_threshold)
          active.push_back(i);
      if (!active.empty() && (!contact.points.empty() || contact.robot_slots)) {
        if (o.object_maximum > 0 &&
            active.size() > static_cast<size_t>(o.object_maximum)) {
          std::vector<double> ranks;
          for (int id : active)
            ranks.push_back(contact.distances[id]);
          auto order = argsort(ranks);
          std::vector<int> selected;
          for (int i = 0; i < o.object_maximum; ++i)
            selected.push_back(active[order[i]]);
          active = std::move(selected);
        }
        std::vector<int> valid, paired;
        for (int id : active) {
          int pair = contact.ids.at(id);
          if (pair >= 0 && static_cast<size_t>(pair) <
                               (contact.robot_slots ? t.geom_ids.size()
                                                    : contact.points.size())) {
            valid.push_back(id);
            paired.push_back(pair);
          }
        }
        auto robot = cache.points(valid);
        std::vector<Vec3> objects;
        if (contact.robot_slots)
          objects = cache.points(paired);
        else
          for (int id : paired)
            objects.push_back(contact.points[id]);
        for (size_t i = 0; i < valid.size(); ++i) {
          int id = valid[i];
          auto jac = cache.jacobians(id).first;
          if (contact.robot_slots) {
            auto &other = cache.jacobians(paired[i]).first;
            for (size_t j = 0; j < jac.size(); ++j)
              jac[j] -= other[j];
          }
          auto residual = vec_res(robot[i], objects[i]);
          for (int k = 0; k < 3; ++k)
            residual[k] -= contact.vectors.at(id)[k];
          append(jac, residual,
                 o.object_cost *
                     clipped((o.object_threshold - contact.distances[id]) /
                                 std::max(o.object_threshold, 1e-8),
                             .5, 1.));
        }
      }
    }
    next_phase("frame_smooth_rows");
    auto smooth = [&](bool temporal) {
      double cost = temporal ? o.temporal_smooth : o.smooth;
      if (!in.previous || cost <= 0 || in.joint_dofs.empty() ||
          (temporal && !in.previous2))
        return;
      std::vector<double> jac(in.joint_dofs.size() * m->nv, 0.), res;
      for (size_t i = 0; i < in.joint_dofs.size(); ++i) {
        jac[i * m->nv + in.joint_dofs[i]] = 1.;
        int adr = in.joint_qpos.at(i);
        double v = q.at(adr) - in.previous->at(adr);
        if (temporal)
          v -= in.previous->at(adr) - in.previous2->at(adr);
        res.push_back(v);
      }
      append(jac, res, std::sqrt(cost));
    };
    smooth(false);
    smooth(true);
    next_phase("frame_self_collision_rows");
    CollisionRows self_rows;
    if (o.self_penetration_cost > 0 || o.self_hard)
      self_rows = self_collision_rows(
          m, d, self_cache,
          std::max({o.self_threshold,
                    o.self_penetration_cost > 0 ? o.self_tolerance : 0.,
                    o.self_hard ? o.self_margin : 0.}));
    if (o.self_penetration_cost > 0)
      for (size_t i = 0; i < self_rows.distances.size(); ++i) {
        double phi = self_rows.distances[i];
        if (o.self_tolerance - phi <= 0)
          continue;
        append(self_rows.jacobians[i], {phi - o.self_tolerance},
               std::sqrt(o.self_penetration_cost));
      }
    next_phase("frame_object_collision_rows");
    CollisionRows object_rows;
    if ((o.object_penetration_cost > 0 || o.object_hard) && in.object_contact &&
        object_cache) {
      object_rows = object_collision_rows(
          q, in.object_contact->pose, object_cache, o.object_margin,
          o.object_collision_threshold, o.object_max_pairs);
      if (o.object_penetration_cost > 0)
        for (size_t i = 0; i < object_rows.distances.size(); ++i) {
          double phi = object_rows.distances[i];
          if (o.object_margin - phi <= 0)
            continue;
          append(object_rows.jacobians[i], {phi - o.object_margin},
                 std::sqrt(o.object_penetration_cost));
        }
    }
    next_phase("frame_bounds_setup");
    if (qp.residual.empty())
      throw std::invalid_argument("need at least one array to concatenate");
    qp.rows = qp.residual.size();
    auto bounds =
        step_bounds(m, q, o.max_dq, o.limits, o.local_box, local, o.dof_boxes);
    auto root_box = [&](const std::vector<int> &ids, double maximum) {
      maximum = std::abs(maximum);
      if (!std::isfinite(maximum))
        return;
      for (int id : ids) {
        bounds.lower[id] = std::max(bounds.lower[id], -maximum);
        bounds.upper[id] = std::min(bounds.upper[id], maximum);
      }
    };
    if (o.root_box) {
      root_box(root_t, o.root_translation_max);
      root_box(root_r, o.root_rotation_max);
    }
    qp.lower = bounds.lower;
    qp.upper = bounds.upper;
    if (o.local_l2)
      qp.groups.push_back(
          {local, o.local_radius, "global_step_size(local_pose)"});
    if (o.root_l2) {
      qp.groups.push_back({root_t, o.root_translation_radius,
                           "root_global_translation_step_size"});
      qp.groups.push_back(
          {root_r, o.root_rotation_radius, "root_global_rotation_step_size"});
    }
    std::vector<double> slack;
    auto constraint = [&](const std::vector<double> &jac, double bound,
                          double cost) {
      for (double x : jac)
        qp.inequality_matrix.push_back(-x);
      qp.inequality_bounds.push_back(bound);
      slack.push_back(cost);
    };
    next_phase("frame_ground_constraints");
    if (o.ground_hard) {
      if (o.ground_collision) {
        auto collision =
            ground_collision_rows(m, d, ground_cache, o.ground_margin,
                                  o.ground_threshold, o.ground_maximum);
        for (size_t i = 0; i < collision.distances.size(); ++i)
          constraint(collision.jacobians[i],
                     collision.distances[i] - o.ground_margin, o.ground_slack);
      } else {
        std::vector<int> candidates = in.selected;
        if (o.ground_all) {
          candidates.resize(t.geom_ids.size());
          std::iota(candidates.begin(), candidates.end(), 0);
        }
        std::vector<double> z;
        if (o.legacy_geometry) {
          auto legacy = legacy_template_world(d, t, candidates);
          for (const auto &p : legacy)
            z.push_back(p[2]);
        } else
          z = template_world_z(d, t, candidates);
        auto selected =
            ground_penetration_slots(z, candidates, o.ground_maximum,
                                     o.ground_threshold, o.ground_margin);
        if (o.legacy_geometry)
          cache.ensure(selected.ids);
        for (size_t i = 0; i < selected.ids.size(); ++i) {
          auto &jac = cache.jacobians(selected.ids[i]).first;
          constraint(std::vector<double>(jac.begin() + 2 * m->nv, jac.end()),
                     selected.z[i] - o.ground_margin, o.ground_slack);
        }
      }
    }
    next_phase("frame_self_constraints");
    if (o.self_hard)
      for (size_t i = 0; i < self_rows.distances.size(); ++i)
        constraint(self_rows.jacobians[i],
                   self_rows.distances[i] - o.self_margin, o.self_slack);
    next_phase("frame_object_constraints");
    if (o.object_hard && in.object_contact && object_cache)
      for (size_t i = 0; i < object_rows.distances.size(); ++i)
        constraint(object_rows.jacobians[i],
                   object_rows.distances[i] - o.object_margin, o.object_slack);
    next_phase("frame_constraint_finalize");
    if (!slack.empty())
      qp.soft_costs = slack;
    phase.reset();
    auto solved = solve_qp_step(qp);
    next_phase("frame_integrate_cost_cleanup");
    mj_integratePos(m, q.data(), solved.dq.data(), 1.);
    q = clamp_joint_ranges(m, q, o.limits);
    std::vector<double> squares;
    for (double x : qp.residual)
      squares.push_back(x * x);
    result.cost = pairwise(squares.data(), squares.size()) / squares.size();
    if (trace)
      result.trace.push_back({q, qp.jacobian, qp.residual, std::move(solved)});
  }
  next_phase("frame_final_fk");
  set_qpos(m, d, q);
  cache.reset();
  return result;
}
} // namespace umr
