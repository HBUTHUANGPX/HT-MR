#include "spark/service/workflows.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <stdexcept>
#include <vector>

#include "spark/core/edit.hpp"
#include "spark/core/human_urdf.hpp"
#include "spark/core/id_qp.hpp"
#include "spark/core/ik.hpp"
#include "spark/core/kdto.hpp"
#include "spark/core/kto.hpp"
#include "spark/io/motion_io.hpp"

namespace htmr::spark {
namespace {

namespace fs = std::filesystem;
using json = nlohmann::json;

Eigen::MatrixXd stack_vecs(const std::vector<Eigen::VectorXd>& vs) {
  if (vs.empty()) return {};
  Eigen::MatrixXd M(static_cast<Eigen::Index>(vs.size()), vs[0].size());
  for (std::size_t k = 0; k < vs.size(); ++k) {
    M.row(static_cast<Eigen::Index>(k)) = vs[k].transpose();
  }
  return M;
}

Eigen::MatrixXd stack_wrenches(const std::vector<Eigen::Matrix<double, kSpatialWrenchDim, 1>>& wl,
                               const std::vector<Eigen::Matrix<double, kSpatialWrenchDim, 1>>& wr) {
  if (wl.empty()) return {};
  Eigen::MatrixXd W(static_cast<Eigen::Index>(wl.size()), kBipedalWrenchDim);
  for (std::size_t k = 0; k < wl.size(); ++k) {
    W.block<1, kSpatialWrenchDim>(static_cast<Eigen::Index>(k), 0) = wl[k].transpose();
    W.block<1, kSpatialWrenchDim>(static_cast<Eigen::Index>(k), kSpatialWrenchDim) =
        wr[k].transpose();
  }
  return W;
}

json ik_metrics_json(const IkMetrics& m) {
  return {
      {"mpbpe_cm", m.mpbpe_cm},
      {"max_pos_err_cm", m.max_pos_err_cm},
      {"mean_ee_rot_err_deg", m.mean_ee_rot_err_deg},
      {"max_joint_limit_violation", m.max_joint_limit_violation},
      {"max_vel_limit_violation", m.max_vel_limit_violation},
      {"nonfinite_count", m.nonfinite_count},
      {"solve_seconds", m.solve_seconds},
      {"fps_throughput", m.fps_throughput},
  };
}

json kto_metrics_json(const KtoMetrics& m) {
  return {
      {"all_converged", m.all_converged},
      {"windows_solved", m.windows_solved},
      {"max_kin_defect", m.max_kin_defect},
      {"min_foot_z_m", m.min_foot_z_m},
      {"max_stance_vel_mps", m.max_stance_vel_mps},
      {"max_stance_omega_rps", m.max_stance_omega_rps},
      {"max_first_contact_tilt_deg", m.max_first_contact_tilt_deg},
      {"min_collision_margin_m", m.min_collision_margin_m},
      {"max_pos_limit_violation", m.max_pos_limit_violation},
      {"max_vel_limit_violation", m.max_vel_limit_violation},
      {"solve_seconds", m.solve_seconds},
  };
}

json id_metrics_json(const IdQpMetrics& m) {
  return {
      {"solved_frames", m.solved_frames},
      {"max_eom_residual", m.max_eom_residual},
      {"max_cwc_violation", m.max_cwc_violation},
      {"max_swing_wrench", m.max_swing_wrench},
      {"max_torque_violation", m.max_torque_violation},
      {"max_torque_ratio", m.max_torque_ratio},
      {"rms_stance_acc", m.rms_stance_acc},
      {"solve_seconds", m.solve_seconds},
  };
}

json kdto_metrics_json(const KdtoMetrics& m) {
  return {
      {"all_converged", m.all_converged},
      {"windows_solved", m.windows_solved},
      {"max_vel_defect", m.max_vel_defect},
      {"max_kin_defect", m.max_kin_defect},
      {"max_eom_residual", m.max_eom_residual},
      {"max_cwc_violation", m.max_cwc_violation},
      {"max_swing_wrench", m.max_swing_wrench},
      {"min_foot_z_m", m.min_foot_z_m},
      {"max_stance_slip_mps", m.max_stance_slip_mps},
      {"max_stance_omega_rps", m.max_stance_omega_rps},
      {"min_collision_margin_m", m.min_collision_margin_m},
      {"max_pos_limit_violation", m.max_pos_limit_violation},
      {"max_vel_limit_violation", m.max_vel_limit_violation},
      {"max_torque_violation", m.max_torque_violation},
      {"max_torque_ratio", m.max_torque_ratio},
      {"solve_seconds", m.solve_seconds},
  };
}

void write_json_if_requested(const fs::path& p, const json& j) {
  if (p.empty()) return;
  if (p.has_parent_path()) fs::create_directories(p.parent_path());
  std::ofstream ofs(p);
  if (!ofs) throw std::runtime_error("Cannot open output JSON: " + p.string());
  ofs << j.dump(2) << "\n";
}

json run_retarget_sequence(const RobotSpec& robot, const SkeletonSequence& seq, PipelineStage stage,
                           bool enable_calibration, const fs::path& out_npz,
                           const IkOptions& ik_opts, const KtoOptions& kto_opts,
                           const IdQpOptions& id_opts, const KdtoOptions& kdto_opts,
                           StageObserver* observer) {
  const CalibratedReference ref = build_calibrated_reference(seq, robot, enable_calibration);
  const IkResult ik = solve_stage1_ik(robot, ref, ik_opts, observer);

  json rep = {
      {"robot", robot.name},
      {"stage", pipeline_stage_name(stage)},
      {"calibrated", enable_calibration},
      {"frames", seq.num_frames},
      {"fps", seq.fps},
      {"ik", ik_metrics_json(ik.metrics)},
  };

  if (stage == PipelineStage::Ik) {
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, ik.q_htmr, nullptr,
                   nullptr, nullptr, nullptr, &seq.contacts);
    return rep;
  }

  const KtoTrajectory kto =
      solve_stage2a_kto(robot, ik.q_pin, seq.contacts, seq.fps, kto_opts, observer);
  rep["kto"] = kto_metrics_json(kto.metrics);

  if (stage == PipelineStage::Kto) {
    const Eigen::MatrixXd V = stack_vecs(kto.v);
    const Eigen::MatrixXd A = stack_vecs(kto.a);
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, kto.q_htmr, &V, &A,
                   nullptr, nullptr, &seq.contacts);
    rep["kto_tracking"] = ik_metrics_json(
        evaluate_kinematic_tracking(robot, ref, kto.q_pin, kto.metrics.solve_seconds));
    return rep;
  }

  const IdQpTrajectory id = solve_stage2b_id_qp(robot, kto, seq.contacts, id_opts, observer);
  rep["id"] = id_metrics_json(id.metrics);

  if (stage == PipelineStage::Id) {
    const Eigen::MatrixXd V = stack_vecs(kto.v);
    const Eigen::MatrixXd A = stack_vecs(id.a);
    const Eigen::MatrixXd Tau = stack_vecs(id.tau_j);
    const Eigen::MatrixXd W = stack_wrenches(id.w_l, id.w_r);
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, kto.q_htmr, &V, &A,
                   &Tau, &W, &seq.contacts);
    return rep;
  }

  const KdtoTrajectory kdto =
      solve_stage2c_kdto(robot, ik.q_pin, kto, id, seq.contacts, kdto_opts, observer);
  const Eigen::MatrixXd V = stack_vecs(kdto.v);
  const Eigen::MatrixXd A = stack_vecs(kdto.a);
  const Eigen::MatrixXd Tau = stack_vecs(kdto.tau_j);
  const Eigen::MatrixXd W = stack_wrenches(kdto.w_l, kdto.w_r);
  save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, kdto.q_htmr, &V, &A,
                 &Tau, &W, &seq.contacts);
  rep["kdto"] = kdto_metrics_json(kdto.metrics);
  rep["kdto_tracking"] = ik_metrics_json(
      evaluate_kinematic_tracking(robot, ref, kdto.q_pin, kdto.metrics.solve_seconds));
  return rep;
}

}  // namespace

PipelineStage parse_pipeline_stage(const std::string& stage_name) {
  if (stage_name == "ik") return PipelineStage::Ik;
  if (stage_name == "kto") return PipelineStage::Kto;
  if (stage_name == "id") return PipelineStage::Id;
  if (stage_name == "kdto") return PipelineStage::Kdto;
  throw std::invalid_argument("Unknown --stage: " + stage_name + " (expected ik|kto|id|kdto)");
}

const char* pipeline_stage_name(PipelineStage stage) {
  switch (stage) {
    case PipelineStage::Ik:
      return "ik";
    case PipelineStage::Kto:
      return "kto";
    case PipelineStage::Id:
      return "id";
    case PipelineStage::Kdto:
      return "kdto";
  }
  return "kdto";
}

EditMode parse_edit_mode(const std::string& mode_name) {
  if (mode_name == "jump_higher") return EditMode::JumpHigher;
  if (mode_name == "connect_standing") return EditMode::ConnectStanding;
  throw std::invalid_argument("Unknown edit --mode: " + mode_name +
                              " (expected jump_higher|connect_standing)");
}

void MotionSliceSpec::validate() const {
  if (motion_path.empty()) throw std::invalid_argument("Missing --motion <path>");
  if (stride == 0) throw std::invalid_argument("--stride must be >= 1");
  if (frame_count.has_value() && *frame_count == 0) {
    throw std::invalid_argument("--frames must be >= 1");
  }
}

SkeletonSequence load_sliced_sequence(const MotionSliceSpec& spec) {
  spec.validate();
  std::optional<std::size_t> max_load = std::nullopt;
  if (spec.frame_count.has_value()) {
    max_load = spec.start_frame + *spec.frame_count;
  }
  SkeletonSequence seq = load_human_sequence(spec.motion_path, spec.smplx_dir, max_load);
  if (spec.start_frame > 0 || spec.frame_count.has_value()) {
    const std::size_t avail = seq.num_frames - std::min(spec.start_frame, seq.num_frames);
    const std::size_t cnt =
        spec.frame_count.has_value() ? std::min(avail, *spec.frame_count) : avail;
    seq = seq.slice(spec.start_frame, cnt);
  }
  if (spec.stride > 1) {
    seq = seq.subsample(spec.stride);
  }
  return seq;
}

nlohmann::json execute_calibrate(const RobotSpec& robot, const CalibrateRequest& req) {
  const SkeletonSequence seq = load_sliced_sequence(req.slice);
  const CalibratedReference cal = build_calibrated_reference(seq, robot, true);
  if (!req.out_urdf.empty()) {
    if (req.out_urdf.has_parent_path()) fs::create_directories(req.out_urdf.parent_path());
    std::ofstream ofs(req.out_urdf);
    if (!ofs) throw std::runtime_error("Cannot open --out-urdf: " + req.out_urdf.string());
    ofs << cal.calibrated_human_urdf.to_urdf_xml();
  }
  json rep = {
      {"robot", robot.name},
      {"num_actuated_joints", robot.actuated_joint_names.size()},
      {"num_end_effectors", cal.summary.num_end_effectors},
      {"wrist_orientation_enabled", cal.summary.wrist_orientation_enabled},
      {"s_root", cal.summary.s_root},
      {"left_upper_arm_scale", cal.summary.left_upper_arm_scale},
      {"left_forearm_scale", cal.summary.left_forearm_scale},
      {"right_upper_arm_scale", cal.summary.right_upper_arm_scale},
      {"right_forearm_scale", cal.summary.right_forearm_scale},
      {"foot_box_half_x_m", robot.left_foot_box.half_length_x},
      {"foot_box_half_y_m", robot.left_foot_box.half_width_y},
  };
  write_json_if_requested(req.out_report, rep);
  return rep;
}

nlohmann::json execute_retarget(const RobotSpec& robot, const RetargetRequest& req,
                                StageObserver* observer) {
  if (req.out_npz.empty()) throw std::invalid_argument("retarget requires --out <path.npz>");
  const SkeletonSequence seq = load_sliced_sequence(req.slice);
  const json rep =
      run_retarget_sequence(robot, seq, req.stage, req.enable_calibration, req.out_npz, req.ik_opts,
                            req.kto_opts, req.id_opts, req.kdto_opts, observer);
  write_json_if_requested(req.out_report, rep);
  return rep;
}

BatchExecutionOutcome execute_batch(const RobotSpec& robot, const BatchRequest& req,
                                    StageObserver* observer) {
  if (req.in_dir.empty() || req.out_dir.empty()) {
    throw std::invalid_argument("batch requires --in-dir <dir> and --out-dir <dir>");
  }
  if (req.stride == 0) throw std::invalid_argument("--stride must be >= 1");

  const fs::path in_dir = fs::absolute(req.in_dir);
  const fs::path out_dir = fs::absolute(req.out_dir);
  if (!fs::is_directory(in_dir)) {
    throw std::runtime_error("batch --in-dir does not exist: " + in_dir.string());
  }

  std::vector<fs::path> clips;
  for (const auto& entry : fs::recursive_directory_iterator(in_dir)) {
    if (!entry.is_regular_file()) continue;
    std::string ext = entry.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (ext == ".npz" || ext == ".bvh") {
      clips.push_back(entry.path());
    }
  }
  std::sort(clips.begin(), clips.end());
  if (clips.empty()) {
    throw std::runtime_error("No .npz or .bvh motion files found in " + in_dir.string());
  }

  const IkOptions ik_opts{};
  const KtoOptions kto_opts{};
  const IdQpOptions id_opts{};
  const KdtoOptions kdto_opts{};

  json clip_reports = json::array();
  std::size_t succeeded = 0;
  std::size_t failed = 0;
  for (const auto& clip : clips) {
    const fs::path rel = clip.lexically_relative(in_dir);
    fs::path dst = out_dir / rel;
    dst.replace_extension(".npz");
    try {
      MotionSliceSpec slice{clip, req.smplx_dir, req.start_frame, req.frame_count, req.stride};
      const SkeletonSequence seq = load_sliced_sequence(slice);
      json r = run_retarget_sequence(robot, seq, req.stage, req.enable_calibration, dst, ik_opts,
                                     kto_opts, id_opts, kdto_opts, observer);
      r["clip"] = rel.generic_string();
      r["out_npz"] = dst.generic_string();
      clip_reports.push_back(std::move(r));
      ++succeeded;
    } catch (const std::exception& e) {
      if (!req.continue_on_error) throw;
      clip_reports.push_back({{"clip", rel.generic_string()}, {"error", e.what()}});
      ++failed;
    }
  }

  json summary = {
      {"robot", robot.name},
      {"stage", pipeline_stage_name(req.stage)},
      {"calibrated", req.enable_calibration},
      {"clips_discovered", clips.size()},
      {"clips_succeeded", succeeded},
      {"clips_failed", failed},
      {"results", std::move(clip_reports)},
  };
  write_json_if_requested(req.out_report, summary);
  return {std::move(summary), failed};
}

nlohmann::json execute_edit(const RobotSpec& robot, const EditRequest& req) {
  if (req.out_npz.empty()) throw std::invalid_argument("edit requires --out <path.npz>");
  const SkeletonSequence seq = load_sliced_sequence(req.slice);
  const CalibratedReference ref = build_calibrated_reference(seq, robot, true);
  const IkResult ik = solve_stage1_ik(robot, ref);

  json rep = {
      {"robot", robot.name},
      {"mode", req.mode == EditMode::JumpHigher ? "jump_higher" : "connect_standing"},
      {"fps", seq.fps},
  };

  if (req.mode == EditMode::JumpHigher) {
    const JumpHigherResult jr =
        edit_jump_higher(robot, ik.q_pin, seq.contacts, seq.fps, req.jump_scale);
    const Eigen::MatrixXd V = stack_vecs(jr.kdto.v);
    const Eigen::MatrixXd A = stack_vecs(jr.kdto.a);
    const Eigen::MatrixXd Tau = stack_vecs(jr.kdto.tau_j);
    const Eigen::MatrixXd W = stack_wrenches(jr.kdto.w_l, jr.kdto.w_r);
    save_spark_npz(req.out_npz, robot.name, seq.fps, robot.actuated_joint_names, jr.kdto.q_htmr, &V,
                   &A, &Tau, &W, &jr.edited_contacts);
    rep["scale_requested"] = jr.scale_requested;
    rep["orig_apex_com_z"] = jr.orig_apex_com_z;
    rep["edited_ref_apex_com_z"] = jr.edited_ref_apex_com_z;
    rep["kdto_apex_com_z"] = jr.kdto_apex_com_z;
    rep["com_excursion_ratio"] = jr.com_excursion_ratio;
    rep["orig_flight_frames"] = jr.orig_flight_frames;
    rep["resampled_flight_frames"] = jr.resampled_flight_frames;
    rep["kdto"] = kdto_metrics_json(jr.kdto.metrics);
  } else {
    const ConnectMotionsResult cr = edit_connect_standing(robot, ik.q_pin, seq.contacts, seq.fps,
                                                          req.prepend_frames, req.append_frames);
    const Eigen::MatrixXd V = stack_vecs(cr.kdto.v);
    const Eigen::MatrixXd A = stack_vecs(cr.kdto.a);
    const Eigen::MatrixXd Tau = stack_vecs(cr.kdto.tau_j);
    const Eigen::MatrixXd W = stack_wrenches(cr.kdto.w_l, cr.kdto.w_r);
    save_spark_npz(req.out_npz, robot.name, seq.fps, robot.actuated_joint_names, cr.kdto.q_htmr, &V,
                   &A, &Tau, &W, &cr.spliced_contacts);
    rep["prepend_stand_frames"] = cr.prepend_stand_frames;
    rep["append_stand_frames"] = cr.append_stand_frames;
    rep["raw_boundary_vel_jump"] = cr.raw_boundary_vel_jump;
    rep["kdto_max_acc"] = cr.kdto_max_acc;
    rep["kdto"] = kdto_metrics_json(cr.kdto.metrics);
  }

  write_json_if_requested(req.out_report, rep);
  return rep;
}

nlohmann::json execute_eval(const RobotSpec& robot, const EvalRequest& req,
                            StageObserver* observer) {
  const SkeletonSequence seq = load_sliced_sequence(req.slice);
  const CalibratedReference ref_uncal = build_calibrated_reference(seq, robot, false);
  const IkResult ik_uncal = solve_stage1_ik(robot, ref_uncal, {}, observer);

  const CalibratedReference ref_cal = build_calibrated_reference(seq, robot, true);
  const IkResult ik_cal = solve_stage1_ik(robot, ref_cal, {}, observer);
  const KtoTrajectory kto =
      solve_stage2a_kto(robot, ik_cal.q_pin, seq.contacts, seq.fps, {}, observer);
  const IdQpTrajectory id = solve_stage2b_id_qp(robot, kto, seq.contacts, {}, observer);
  const KdtoTrajectory kdto =
      solve_stage2c_kdto(robot, ik_cal.q_pin, kto, id, seq.contacts, {}, observer);

  json rep = {
      {"robot", robot.name},
      {"frames", seq.num_frames},
      {"fps", seq.fps},
      {"ik_uncalibrated", ik_metrics_json(ik_uncal.metrics)},
      {"ik_calibrated", ik_metrics_json(ik_cal.metrics)},
      {"kto", kto_metrics_json(kto.metrics)},
      {"kto_tracking", ik_metrics_json(evaluate_kinematic_tracking(robot, ref_cal, kto.q_pin,
                                                                   kto.metrics.solve_seconds))},
      {"id_qp", id_metrics_json(id.metrics)},
      {"kdto", kdto_metrics_json(kdto.metrics)},
      {"kdto_tracking", ik_metrics_json(evaluate_kinematic_tracking(robot, ref_cal, kdto.q_pin,
                                                                    kdto.metrics.solve_seconds))},
  };
  write_json_if_requested(req.out_report, rep);
  return rep;
}

}  // namespace htmr::spark
