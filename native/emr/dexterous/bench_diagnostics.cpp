#include "bench_diagnostics.hpp"
#include "cavity_object_parts.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace htmr::emr {
namespace {
using J = umr::Value;
using Clock = std::chrono::steady_clock;
void require(bool ok, const char* why) { if (!ok) throw std::invalid_argument(why); }
J count(std::size_t n) { return J::integer(std::to_string(n)); }
J real(double x) { return std::isfinite(x) ? J::floating(x) : J{}; }
double elapsed(Clock::time_point start) { return std::chrono::duration<double>(Clock::now() - start).count(); }
double quantile(std::vector<double> x, double fraction) {
  if (x.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(x.begin(), x.end());
  const double pos = fraction * (x.size() - 1); const auto i = static_cast<std::size_t>(pos);
  if (i + 1 == x.size()) return x[i];
  const double t = pos - i, d = x[i + 1] - x[i];
  return t >= .5 ? x[i + 1] - d * (1 - t) : x[i] + d * t;
}
double median(std::vector<double> x) {
  if (x.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(x.begin(), x.end()); const auto n = x.size();
  return n % 2 ? x[n / 2] : (x[n / 2 - 1] + x[n / 2]) / 2;
}
double average(const std::vector<int>& v) {
  return v.empty() ? std::numeric_limits<double>::quiet_NaN() :
    std::accumulate(v.begin(), v.end(), 0.) / v.size();
}
J part_info(const HandObjectPartsTrace& trace) {
  J info = J::object(); std::size_t max_planes = 0; double error = 0;
  for (const auto& p : trace.reduced) { max_planes = std::max(max_planes, p.planes.size()); error = std::max(error, p.reduction_error); }
  info.set("parts", count(trace.reduced.size())); info.set("planes_per_part_max", count(max_planes));
  info.set("reduction_error_mm_max", real(1000 * error)); return info;
}
J pseudo_info(const HandPseudoObjectTrace& trace, const HandPseudoObjectOptions& options,
              const HandAnchors& anchors) {
  std::size_t with_anchor = 0, without_hull = 0, widened = 0, widened_anchor = 0;
  std::vector<double> points, ranges, radii;
  for (std::size_t t = 0; t < trace.frame_hull.size(); ++t) {
    bool active = false; for (std::size_t region = 0; region < 15; ++region) active = active || anchors[t][region].active;
    with_anchor += active; without_hull += trace.frame_hull[t] < 0;
    widened += trace.widened[t]; widened_anchor += trace.widened[t] && active;
    const int hull = trace.frame_hull[t]; points.push_back(hull < 0 ? 0 : trace.num_points.at(hull));
    ranges.push_back(trace.frame_range[t][1] - trace.frame_range[t][0]);
    if (hull >= 0) radii.push_back(1000 * trace.inradii.at(hull));
  }
  J info = J::object(); info.set("k", J::integer(std::to_string(options.k)));
  info.set("min_points", J::integer(std::to_string(options.min_points))); info.set("min_inradius_mm", real(1000 * options.min_inradius));
  info.set("num_hulls", count(trace.num_points.size())); info.set("frames", count(anchors.size()));
  info.set("frames_with_anchors", count(with_anchor)); info.set("frames_without_hull", count(without_hull));
  info.set("frames_widened", count(widened)); info.set("frames_widened_with_anchors", count(widened_anchor));
  info.set("points_per_frame_median", real(points.empty() ? 0 : median(points)));
  info.set("range_frames_median", real(ranges.empty() ? 0 : median(ranges)));
  info.set("inradius_mm_median", real(radii.empty() ? 0 : median(radii)));
  info.set("inradius_mm_min", real(radii.empty() ? 0 : *std::min_element(radii.begin(), radii.end())));
  return info;
}
double field_depth_mm(const HandPoints& points, const DexterousHandFrame& frame) {
  if (frame.targets.has_object == 0 || frame.object_parts.size() == 0) return 0;
  const std::size_t planes = frame.object_planes.size() / frame.object_parts.size();
  double deepest = 0;
  for (const auto& p : points) {
    double sd = std::numeric_limits<double>::infinity();
    for (Eigen::Index part = 0; part < frame.object_parts.size(); ++part) {
      // human_penetration queries the full field, independently of the
      // near-human part mask used by the solver's frame preparation.
      double bound = -std::numeric_limits<double>::infinity();
      for (std::size_t j = 0; j < planes; ++j) {
        const auto& e = frame.object_planes[part * planes + j];
        bound = std::max(bound, ((p[0] * e.normal[0] + p[1] * e.normal[1]) + p[2] * e.normal[2]) + e.offset);
      }
      sd = std::min(sd, bound);
    }
    deepest = std::max(deepest, -sd);
  }
  return deepest * 1000;
}
struct Scored { double penetration = 0, palm_gap = 0, total = 0; };
Scored score(const DexterousHandModel& model, DexterousHandFrame frame,
             const Eigen::VectorXd& q, const Eigen::VectorXd& previous,
             const std::vector<Eigen::Vector3d>& previous_samples,
             const Eigen::VectorXd& previous_active, bool has_previous,
             const DexterousRowConfig& cost, std::vector<Eigen::Vector3d>* selected) {
  auto& targets = frame.targets; targets.previous_q = previous; targets.prior_q = previous;
  targets.prior_translation_weight = targets.prior_rotation_weight = 0;
  targets.prior_joint_weight = Eigen::VectorXd::Zero(q.size() - 6);
  targets.reference_step = Eigen::VectorXd::Zero(q.size()); targets.has_previous = has_previous;
  for (std::size_t i = 0; i < targets.pads.size(); ++i) {
    targets.pads[i].previous = previous_samples[i];
    targets.pads[i].previous_valid = previous_active[i] * targets.pads[i].active * has_previous;
  }
  auto prepared = model.prepare(dexterous_card_to_x(q, RowExecutionContext::CompiledSequence), frame);
  auto rows = dexterous_cost_rows(prepared.rows, cost, 0, ArithmeticProfile::Legacy, RowExecutionContext::CompiledSequence);
  Scored result;
  result.penetration = prepared.all_depths_mm.maxCoeff();
  require(rows.hard.size() > rows.object.size(), "bench diagnostics: missing palm tests");
  result.palm_gap = rows.hard.tail(rows.hard.size() - rows.object.size()).minCoeff() + cost.m_mm;
  result.total = dexterous_card_costs(prepared.rows, cost, prepared.all_depths_mm).total();
  if (selected) {
    selected->clear(); for (const auto& p : prepared.rows.pads) selected->push_back(p.point);
  }
  return result;
}
J band_info(const HandAnchorBandReport& r) {
  J v = J::object(); v.set("max_depth_mm", real(r.max_depth_mm)); v.set("moved_frac", real(r.moved_frac));
  v.set("moved_mm_max", real(r.moved_mm_max)); v.set("pulled_in_frac", real(r.pulled_in_frac));
  if (r.min_depth_mm >= 0) { v.set("min_depth_mm", real(r.min_depth_mm)); v.set("pull_mm", real(r.pull_mm)); }
  return v;
}
J pocket_info(const HandCavityReport& r) {
  J v = J::object(); v.set("hand_points_in_air", count(r.hand_points_in_air));
  v.set("wall_distance_mm_max", real(r.wall_distance_mm_max)); v.set("pocket_cm3", real(r.pocket_cm3)); return v;
}
} // namespace

J hand_bench_diagnostics(const HandRobotSpec& spec, const NativeHumanHandInput& input,
    const HandContactSourceInput& source, const HandThumbMap& thumb,
    const HandPipelineOptions& options, const HandPipelineResult& result,
    const std::vector<DexterousHandFrame>& objects,
    const std::vector<std::string>& body_names) {
  const std::size_t T = result.q.rows();
  require(T && result.q_raw.rows() == static_cast<Eigen::Index>(T) && result.q_init.rows() == static_cast<Eigen::Index>(T),
          "bench diagnostics: invalid result dimensions");
  require(result.q.cols() >= 6 && result.q_raw.cols() == result.q.cols() &&
          result.q_init.cols() == result.q.cols() && result.q.allFinite() &&
          result.q_raw.allFinite() && result.q_init.allFinite(), "bench diagnostics: invalid trajectories");
  require(body_names.empty() || body_names.size() == source.bodies.size(), "bench diagnostics: body name count");
  J info = J::object(), diag = J::object();
  if (result.raw_frames.empty() && result.keypoint_result) {
    const auto& k = *result.keypoint_result;
    diag.set("stage1_iters_mean", real(average(k.stage1_iterations))); diag.set("stage2_iters_mean", real(average(k.stage2_iterations)));
    std::size_t capped = 0; for (std::size_t t = 1; t < k.stage2_iterations.size(); ++t) capped += k.stage2_iterations[t] >= options.interaction.iters;
    diag.set("stage2_capped_frac", real(T > 1 ? double(capped) / (T - 1) : 0));
    diag.set("solver_pen_mm_max", k.penetration_mm.empty() ? J{} : real(*std::max_element(k.penetration_mm.begin(), k.penetration_mm.end())));
    HandObjectPartsOptions part_options; part_options.max_planes = options.object_max_planes;
    part_options.near_hand_m.reset();
    HandObjectPartsTrace trace;
    prepare_hand_object_parts(source.bodies, T, {}, part_options, &trace);
    if (options.interaction.cavity_plug_mm >= 0 && source.bodies.size() == 1 &&
        !result.metric_solids.empty() && result.metric_solids[0]) {
      std::vector<HandObjectConvexBody> convex{{trace.decomposed_vertices.at(0), source.bodies[0].poses}};
      HandCavityPartsOptions cavity; cavity.min_depth_m = .001 * options.interaction.cavity_plug_mm;
      std::vector<HandCavityPartsReport> reports;
      prepare_hand_convex_parts_with_cavities(convex, T, {}, result.metric_solids, part_options, cavity, &trace, &reports);
      J report = J::object(); const auto& plug = reports.at(0);
      report.set("min_depth_mm", real(plug.min_depth_mm)); report.set("parts", count(plug.parts));
      report.set("covered", real(plug.covered)); report.set("dropped_pieces", count(plug.dropped_pieces));
      const auto human = prepare_human_hand(input.motion, input.surface, input.mapping, spec.side);
      HandSurfaceSettings settings; settings.cavity_plug_mm = options.interaction.cavity_plug_mm;
      const auto surface = prepare_hand_surface(human, result.anchors, source.bodies, settings, options.surface_grid);
      if (!surface.cavity_reports.empty()) {
        const auto pocket = pocket_info(surface.cavity_reports[0]);
        for (const auto& [key, value] : pocket.entries) report.set(key, value);
      }
      diag.set("cavity_plug", report);
    }
    J object = J::object(); object.set("kind", J::string("mesh")); object.set("parts", part_info(trace));
    info.set("object_info", object); diag.set("object_parts", count(trace.reduced.size()));
    info.set("diagnostics", diag); return info;
  }
  require(result.raw_frames.size() == T && result.anchors.size() == T, "bench diagnostics: raw frame count");
  const auto human = prepare_human_hand(input.motion, input.surface, input.mapping, spec.side);
  auto settings = options.surface; settings.surface_iters = options.surface_iterations; settings.articulated = options.articulated_object;
  const auto surface = prepare_hand_surface(human, result.anchors, source.bodies, settings, options.surface_grid);
  auto collision = objects; HandObjectPartsTrace part_trace; HandPseudoObjectTrace pseudo_trace;
  std::vector<HandCavityPartsReport> plugs;
  const bool mesh = options.object_collision && !source.bodies.empty();
  if (mesh) {
    HandObjectPartsOptions part_options; part_options.max_planes = options.object_max_planes;
    HandCavityPartsOptions cavity; cavity.min_depth_m = .001 * std::max(0., settings.cavity_plug_mm);
    cavity.articulated = options.articulated_object || source.bodies.size() > 1;
    if (collision.empty()) {
      collision = prepare_hand_object_parts_with_cavities(source.bodies, T, human.surface.vertices,
        surface.solids, part_options, cavity, &part_trace, &plugs);
    } else {
      // The production pipeline consumes explicit frames as supplied. The
      // dataset adapter supplies its bare parts here, so do not report extra
      // cavity parts that the optimization never consumed.
      part_options.near_hand_m.reset();
      prepare_hand_object_parts(source.bodies, T, {}, part_options, &part_trace);
      if (!surface.solids.empty() && source.bodies.size() == 1 &&
          !cavity.articulated && surface.solids[0])
        plugs.push_back(prepare_hand_cavity_parts(*surface.solids[0], cavity).report);
    }
  }
  if (!mesh && options.pseudo_object) {
    // The pseudo-object is built before an optional solver-only anchor clamp.
    auto rebuilt = prepare_hand_pseudo_object(human, result.anchors, options.pseudo, &pseudo_trace);
    if (collision.empty()) collision = std::move(rebuilt);
  }
  const auto geometry = derive_hand_production_geometry(spec);
  DexterousHandModel model(geometry.solver, spec.urdf.string(), options.cluster_size);
  const auto prepared = prepare_hand_clip(geometry, model, human, surface.anchors, thumb,
    options.preparation, collision, &result.q_init);
  // Initialization already happened during the solve. Its separate duration
  // is not retained; charging this reconstruction would misreport solve time.
  J timing = J::object(); timing.set("init_s", real(result.initialization_seconds));
  if (result.surface_result || result.surface_seconds != 0) {
    J stages = result.surface_result?result.surface_result->timing:J::object();
    timing.set("surface_parts", stages);
  }
  const auto& cost = options.preparation.sequence.solve.cost;
  std::vector<double> human_depth, human_active, init_depth, solution_depth;
  std::size_t feasible = 0, init_rejected = 0, init_pen_rejected = 0, human_deep = 0;
  double iterations = 0, max_relative = 0;
  Eigen::VectorXd previous = Eigen::VectorXd::Zero(model.robot().nv());
  Eigen::VectorXd previous_init = previous, previous_active = Eigen::VectorXd::Zero(model.geometry().pads.size());
  std::vector<Eigen::Vector3d> selected(model.geometry().pads.size(), Eigen::Vector3d::Zero()), init_selected = selected;
  const auto score_start = Clock::now();
  for (std::size_t t = 0; t < T; ++t) {
    auto frame = prepared.inputs[t].frame;
    frame.near_count = options.near_count; frame.near_mm = options.near_mm; frame.active_pads = options.active_pads;
    frame.cull_k = options.cull_k; frame.cull_min = options.cull_min;
    const auto raw = score(model, frame, result.q_raw.row(t).transpose(), previous, selected, previous_active, t > 0, cost, &selected);
    const auto init = score(model, frame, result.q_init.row(t).transpose(), previous_init, init_selected, previous_active, t > 0, cost, &init_selected);
    solution_depth.push_back(raw.penetration); init_depth.push_back(init.penetration);
    init_rejected += init.penetration > cost.delta_max_mm || init.palm_gap < cost.m_mm;
    init_pen_rejected += init.penetration > cost.delta_max_mm;
    const auto& r = result.raw_frames[t].solve.result;
    feasible += r.evaluation.violation <= 0; iterations += r.iterations;
    max_relative = std::max(max_relative, std::abs(r.evaluation.total - raw.total) / std::max(std::abs(raw.total), 1.));
    bool anchored = false;
    for (std::size_t i = 0; i < frame.targets.pads.size(); ++i) { previous_active[i] = frame.targets.pads[i].active; anchored = anchored || previous_active[i] > 0; }
    if (!human.surface.vertices.empty() && !human.surface.vertices.front().empty() && !human.surface.faces.empty()) {
      const double h = field_depth_mm(human.surface.vertices[t], frame); human_depth.push_back(h);
      human_deep += h > cost.delta_max_mm; if (anchored) human_active.push_back(h);
    }
    previous = result.q_raw.row(t).transpose(); previous_init = result.q_init.row(t).transpose();
  }
  timing.set("score_s", real(elapsed(score_start)));
  diag.set("frames", count(T)); diag.set("num_iterations", count(1)); diag.set("has_object", J::logical(true));
  diag.set("human_depth_mm_median", real(median(human_depth))); diag.set("human_depth_mm_p90", real(quantile(human_depth, .9)));
  diag.set("human_depth_mm_max", human_depth.empty() ? J{} : real(*std::max_element(human_depth.begin(), human_depth.end())));
  diag.set("human_depth_mm_median_anchor_frames", real(median(human_active)));
  diag.set("human_depth_frac_gt_delta_max", human_depth.empty() ? J{} : real(double(human_deep) / human_depth.size()));
  diag.set("q_init_reject_frac", real(double(init_rejected) / T)); diag.set("q_init_pen_reject_frac", real(double(init_pen_rejected) / T));
  diag.set("q_init_depth_mm_median", real(median(init_depth))); diag.set("all_rejected_frac", real(0));
  diag.set("all_rejected_iterations_per_frame", real(0)); diag.set("feasible_frames", real(double(feasible) / T));
  diag.set("solution_depth_mm_median", real(median(solution_depth))); diag.set("hard_allow_mm_median", real(cost.delta_max_mm));
  diag.set("frax_variant", J::string(options.variant)); diag.set("iterations_mean", real(iterations / T));
  diag.set("merit_vs_card_total_maxrel", real(max_relative));
  if (result.surface_result && settings.surface_skip_far_mm >= 0) {
    J surface_diag = J::object();
    surface_diag.set("skipped_far_frac", real(result.surface_result->stats.skipped_far_frac));
    diag.set("surface_polish", surface_diag);
  }
  if (surface.band_report.applied) diag.set("anchor_depth_clamp", band_info(surface.band_report));
  if (!surface.solids.empty()) {
    if (!settings.articulated && source.bodies.size() == 1 && surface.solids[0]) {
      J report = J::object();
      if (!plugs.empty()) {
        report.set("min_depth_mm", real(plugs[0].min_depth_mm)); report.set("parts", count(plugs[0].parts));
        report.set("covered", real(plugs[0].covered)); report.set("dropped_pieces", count(plugs[0].dropped_pieces));
      }
      const auto pocket = pocket_info(surface.cavity_reports[0]); for (const auto& p : pocket.entries) report.set(p.first, p.second);
      diag.set("cavity_plug", report);
    }
    if (settings.articulated && options.surface_iterations > 0) {
      J reports = J::array(); for (std::size_t i = 0; i < source.bodies.size(); ++i) {
        J report = J::object(); report.set("body", J::string(body_names.empty() ? "" : body_names[i])); report.set("cavity", J::logical(bool(surface.solids[i])));
        if (surface.solids[i]) { const auto pocket = pocket_info(surface.cavity_reports[i]); for (const auto& p : pocket.entries) report.set(p.first, p.second); }
        reports.items.push_back(report);
      }
      diag.set("surface_bodies", reports);
    }
  }
  J object = J::object(); object.set("kind", J::string(mesh ? "mesh" : "pseudo")); object.set("w_obj", real(cost.w_obj));
  std::size_t points = 0; bool empty = true;
  for (const auto& f : collision) empty = empty && f.targets.has_object == 0;
  if (mesh) {
    for (const auto& p : part_trace.reduced) points += p.hull_vertices.size();
    if (!part_trace.reduced.empty()) object.set("parts", part_info(part_trace));
  } else {
    for (const auto& frame : result.anchors) for (std::size_t region = 0; region < 15; ++region) points += frame[region].active;
    if (!pseudo_trace.frame_hull.empty()) object.set("local_hulls", pseudo_info(pseudo_trace, options.pseudo, result.anchors));
  }
  object.set("num_points", count(points)); object.set("empty", J::logical(empty));
  info.set("timing", timing); info.set("object_info", object);
  info.set("human_penetration_mm_max", real(human_depth.empty() ? 0 : *std::max_element(human_depth.begin(), human_depth.end())));
  info.set("feasible_frames", real(double(feasible) / T)); info.set("all_rejected_iterations", real(0)); info.set("diagnostics", diag);
  return info;
}
} // namespace htmr::emr
