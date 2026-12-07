#include "edit.hpp"
#include "human_urdf.hpp"
#include "id_qp.hpp"
#include "ik.hpp"
#include "kdto.hpp"
#include "kto.hpp"
#include "motion_io.hpp"
#include "robot_spec.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace htmr::spark;

namespace {

constexpr const char* kSparkVersion =
    "spark-native 3.0.0 (HT-MR v3.0 native SPARK Stage 1 & Stage 2)";

std::string get_arg(const std::vector<std::string>& args,
                    const std::string& flag,
                    const std::string& def = "") {
  for (std::size_t i = 0; i + 1 < args.size(); ++i) {
    if (args[i] == flag) return args[i + 1];
  }
  return def;
}

bool has_flag(const std::vector<std::string>& args, const std::string& flag) {
  for (const auto& a : args) {
    if (a == flag) return true;
  }
  return false;
}

fs::path resolve_smplx_dir(const std::vector<std::string>& args) {
  const std::string explicit_dir = get_arg(args, "--smplx-dir");
  if (!explicit_dir.empty()) return explicit_dir;
  if (const char* env_s = std::getenv("SPARK_BODY_MODELS_DIR"); env_s && *env_s) {
    return env_s;
  }
  if (const char* env_e = std::getenv("EMR_BODY_MODELS_DIR"); env_e && *env_e) {
    return env_e;
  }
  return {};
}

Eigen::MatrixXd stack_vecs(const std::vector<Eigen::VectorXd>& vs) {
  if (vs.empty()) return {};
  Eigen::MatrixXd M(static_cast<Eigen::Index>(vs.size()), vs[0].size());
  for (std::size_t k = 0; k < vs.size(); ++k) {
    M.row(static_cast<Eigen::Index>(k)) = vs[k].transpose();
  }
  return M;
}

Eigen::MatrixXd stack_wrenches(const std::vector<Eigen::Matrix<double, 6, 1>>& wl,
                               const std::vector<Eigen::Matrix<double, 6, 1>>& wr) {
  if (wl.empty()) return {};
  Eigen::MatrixXd W(static_cast<Eigen::Index>(wl.size()), 12);
  for (std::size_t k = 0; k < wl.size(); ++k) {
    W.block<1, 6>(static_cast<Eigen::Index>(k), 0) = wl[k].transpose();
    W.block<1, 6>(static_cast<Eigen::Index>(k), 6) = wr[k].transpose();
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

void write_json_file(const fs::path& p, const json& j) {
  if (p.has_parent_path()) fs::create_directories(p.parent_path());
  std::ofstream ofs(p);
  if (!ofs) throw std::runtime_error("Cannot open output JSON: " + p.string());
  ofs << j.dump(2) << "\n";
}

SkeletonSequence load_sliced_motion_file(const fs::path& motion_path,
                                         const fs::path& smplx_dir,
                                         const std::string& start_s,
                                         const std::string& frames_s,
                                         const std::string& stride_s = "") {
  const std::size_t start =
      start_s.empty() ? 0 : static_cast<std::size_t>(std::stoul(start_s));
  const std::size_t stride =
      stride_s.empty() ? 1 : static_cast<std::size_t>(std::stoul(stride_s));
  if (stride == 0) throw std::invalid_argument("--stride must be >= 1");
  std::optional<std::size_t> max_load = std::nullopt;
  if (!frames_s.empty()) {
    max_load = start + static_cast<std::size_t>(std::stoul(frames_s));
  }
  SkeletonSequence seq = load_human_sequence(motion_path, smplx_dir, max_load);
  if (start > 0 || !frames_s.empty()) {
    const std::size_t cnt =
        frames_s.empty() ? (seq.num_frames - start)
                         : std::min(seq.num_frames - std::min(start, seq.num_frames),
                                    static_cast<std::size_t>(std::stoul(frames_s)));
    seq = seq.slice(start, cnt);
  }
  if (stride > 1) {
    seq = seq.subsample(stride);
  }
  return seq;
}

SkeletonSequence load_sliced_motion(const std::vector<std::string>& args) {
  const std::string motion_str = get_arg(args, "--motion");
  if (motion_str.empty()) throw std::invalid_argument("Missing --motion <path>");
  return load_sliced_motion_file(motion_str, resolve_smplx_dir(args),
                                 get_arg(args, "--start"), get_arg(args, "--frames"),
                                 get_arg(args, "--stride"));
}

json run_retarget_clip(const RobotSpec& robot,
                       const SkeletonSequence& seq,
                       const std::string& stage,
                       bool do_cal,
                       const fs::path& out_npz) {
  const CalibratedReference ref = build_calibrated_reference(seq, robot, do_cal);
  const IkResult ik = solve_stage1_ik(robot, ref);

  json rep = {
      {"robot", robot.name},
      {"stage", stage},
      {"calibrated", do_cal},
      {"frames", seq.num_frames},
      {"fps", seq.fps},
      {"ik", ik_metrics_json(ik.metrics)},
  };

  if (stage == "ik") {
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, ik.q_htmr,
                   nullptr, nullptr, nullptr, nullptr, &seq.contacts);
  } else if (stage == "kto") {
    const KtoTrajectory kto = solve_stage2a_kto(robot, ik.q_pin, seq.contacts, seq.fps);
    const Eigen::MatrixXd V = stack_vecs(kto.v);
    const Eigen::MatrixXd A = stack_vecs(kto.a);
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, kto.q_htmr,
                   &V, &A, nullptr, nullptr, &seq.contacts);
    rep["kto"] = kto_metrics_json(kto.metrics);
    rep["kto_tracking"] = ik_metrics_json(
        evaluate_kinematic_tracking(robot, ref, kto.q_pin, kto.metrics.solve_seconds));
  } else if (stage == "id") {
    const KtoTrajectory kto = solve_stage2a_kto(robot, ik.q_pin, seq.contacts, seq.fps);
    const IdQpTrajectory id = solve_stage2b_id_qp(robot, kto, seq.contacts);
    const Eigen::MatrixXd V = stack_vecs(kto.v);
    const Eigen::MatrixXd A = stack_vecs(id.a);
    const Eigen::MatrixXd Tau = stack_vecs(id.tau_j);
    const Eigen::MatrixXd W = stack_wrenches(id.w_l, id.w_r);
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, kto.q_htmr,
                   &V, &A, &Tau, &W, &seq.contacts);
    rep["kto"] = kto_metrics_json(kto.metrics);
    rep["id"] = id_metrics_json(id.metrics);
  } else if (stage == "kdto") {
    const KtoTrajectory kto = solve_stage2a_kto(robot, ik.q_pin, seq.contacts, seq.fps);
    const IdQpTrajectory id = solve_stage2b_id_qp(robot, kto, seq.contacts);
    const KdtoTrajectory kdto =
        solve_stage2c_kdto(robot, ik.q_pin, kto, id, seq.contacts);
    const Eigen::MatrixXd V = stack_vecs(kdto.v);
    const Eigen::MatrixXd A = stack_vecs(kdto.a);
    const Eigen::MatrixXd Tau = stack_vecs(kdto.tau_j);
    const Eigen::MatrixXd W = stack_wrenches(kdto.w_l, kdto.w_r);
    save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, kdto.q_htmr,
                   &V, &A, &Tau, &W, &seq.contacts);
    rep["kto"] = kto_metrics_json(kto.metrics);
    rep["id"] = id_metrics_json(id.metrics);
    rep["kdto"] = kdto_metrics_json(kdto.metrics);
    rep["kdto_tracking"] = ik_metrics_json(
        evaluate_kinematic_tracking(robot, ref, kdto.q_pin, kdto.metrics.solve_seconds));
  } else {
    throw std::invalid_argument("Unknown --stage: " + stage +
                                " (expected ik|kto|id|kdto)");
  }
  return rep;
}

void print_usage() {
  std::cout
      << kSparkVersion << "\n"
      << "Usage: spark-native <calibrate|retarget|batch|edit|eval> [options]\n\n"
      << "Subcommands:\n"
      << "  calibrate  --robot <g1|piplus|json> --motion <file> [--out-urdf <human.urdf>] [--out-report <r.json>]\n"
      << "  retarget   --robot <g1|piplus|json> --motion <file> [--stage ik|kto|id|kdto] --out <out.npz> [--out-report <r.json>]\n"
      << "  batch      --robot <g1|piplus|json> --in-dir <dir> --out-dir <dir> [--stage ik|kto|id|kdto] [--out-report <r.json>]\n"
      << "  edit       --robot <g1|piplus|json> --motion <file> --mode <jump_higher|connect_standing> --out <out.npz> [--out-report <r.json>]\n"
      << "  eval       --robot <g1|piplus|json> --motion <file> [--out-report <bench.json>]\n\n"
      << "Common options:\n"
      << "  --repo <dir>          Repository/package root override\n"
      << "  --smplx-dir <dir>     SMPL-X model directory (contains SMPLX_NEUTRAL.npz)\n"
      << "  --start <frame>       Start frame index (default: 0)\n"
      << "  --frames <count>      Source frames to slice before striding\n"
      << "  --stride <step>       Frame subsampling stride (default: 1)\n"
      << "  --mu <coeff>          Override foot-ground Coulomb friction coefficient\n"
      << "  --no-calibration      Disable Stage 1 skeleton-parameter alignment (ablation)\n\n"
      << "Environment overrides:\n"
      << "  SPARK_CONFIG_DIR      Robot config directory (defaults to configs/spark or ../share/htmr/configs/spark)\n"
      << "  SPARK_ASSETS_DIR      Robot URDF/mesh root directory (fallback: EMR_ASSETS_DIR)\n"
      << "  SPARK_BODY_MODELS_DIR SMPL-X model directory (fallback: EMR_BODY_MODELS_DIR)\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2) {
      print_usage();
      return 1;
    }
    const std::string subcmd = argv[1];
    if (subcmd == "--help" || subcmd == "-h") {
      print_usage();
      return 0;
    }
    if (subcmd == "--version" || subcmd == "-V") {
      std::cout << kSparkVersion << "\n";
      return 0;
    }

    std::vector<std::string> args(argv + 2, argv + argc);
    if (has_flag(args, "--help") || has_flag(args, "-h")) {
      print_usage();
      return 0;
    }

    const fs::path repo = get_arg(args, "--repo");
    const std::string robot_arg = get_arg(args, "--robot", "unitree_g1");
    RobotSpec robot = load_robot_spec(robot_arg, repo);
    const std::string mu_s = get_arg(args, "--mu");
    if (!mu_s.empty()) robot.friction_mu = std::stod(mu_s);

    if (subcmd == "batch") {
      const std::string in_dir_s = get_arg(args, "--in-dir");
      const std::string out_dir_s = get_arg(args, "--out-dir");
      if (in_dir_s.empty() || out_dir_s.empty()) {
        throw std::invalid_argument("batch requires --in-dir <dir> and --out-dir <dir>");
      }
      const fs::path in_dir = fs::absolute(in_dir_s);
      const fs::path out_dir = fs::absolute(out_dir_s);
      if (!fs::is_directory(in_dir)) {
        throw std::runtime_error("batch --in-dir does not exist: " + in_dir.string());
      }
      const std::string stage = get_arg(args, "--stage", "kdto");
      const bool do_cal = !has_flag(args, "--no-calibration");
      const bool continue_on_error = has_flag(args, "--continue-on-error");
      const fs::path smplx_dir = resolve_smplx_dir(args);
      const std::string start_s = get_arg(args, "--start");
      const std::string frames_s = get_arg(args, "--frames");
      const std::string stride_s = get_arg(args, "--stride");

      std::vector<fs::path> clips;
      for (const auto& entry : fs::recursive_directory_iterator(in_dir)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
        if (ext == ".npz" || ext == ".bvh") {
          clips.push_back(entry.path());
        }
      }
      std::sort(clips.begin(), clips.end());
      if (clips.empty()) {
        throw std::runtime_error("No .npz or .bvh motion files found in " + in_dir.string());
      }

      json clip_reports = json::array();
      std::size_t succeeded = 0;
      std::size_t failed = 0;
      for (const auto& clip : clips) {
        const fs::path rel = clip.lexically_relative(in_dir);
        fs::path dst = out_dir / rel;
        dst.replace_extension(".npz");
        try {
          const SkeletonSequence seq =
              load_sliced_motion_file(clip, smplx_dir, start_s, frames_s, stride_s);
          json r = run_retarget_clip(robot, seq, stage, do_cal, dst);
          r["clip"] = rel.generic_string();
          r["out_npz"] = dst.generic_string();
          clip_reports.push_back(std::move(r));
          ++succeeded;
        } catch (const std::exception& e) {
          if (!continue_on_error) throw;
          clip_reports.push_back(
              {{"clip", rel.generic_string()}, {"error", e.what()}});
          ++failed;
        }
      }

      json summary = {
          {"robot", robot.name},
          {"stage", stage},
          {"calibrated", do_cal},
          {"clips_discovered", clips.size()},
          {"clips_succeeded", succeeded},
          {"clips_failed", failed},
          {"results", std::move(clip_reports)},
      };
      const std::string out_rep = get_arg(args, "--out-report");
      if (!out_rep.empty()) write_json_file(out_rep, summary);
      std::cout << summary.dump(2) << "\n";
      return failed == 0 ? 0 : 2;
    }

    const SkeletonSequence seq = load_sliced_motion(args);

    if (subcmd == "calibrate") {
      const CalibratedReference cal = build_calibrated_reference(seq, robot, true);
      const std::string out_urdf = get_arg(args, "--out-urdf");
      if (!out_urdf.empty()) {
        const fs::path up(out_urdf);
        if (up.has_parent_path()) fs::create_directories(up.parent_path());
        std::ofstream ofs(up);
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
      const std::string out_rep = get_arg(args, "--out-report");
      if (!out_rep.empty()) write_json_file(out_rep, rep);
      std::cout << rep.dump(2) << "\n";
      return 0;
    }

    if (subcmd == "retarget") {
      const std::string stage = get_arg(args, "--stage", "kdto");
      const bool do_cal = !has_flag(args, "--no-calibration");
      const std::string out_npz = get_arg(args, "--out");
      if (out_npz.empty()) throw std::invalid_argument("retarget requires --out <path.npz>");

      const json rep = run_retarget_clip(robot, seq, stage, do_cal, out_npz);
      const std::string out_rep = get_arg(args, "--out-report");
      if (!out_rep.empty()) write_json_file(out_rep, rep);
      std::cout << rep.dump(2) << "\n";
      return 0;
    }

    if (subcmd == "edit") {
      const std::string mode = get_arg(args, "--mode", "jump_higher");
      const std::string out_npz = get_arg(args, "--out");
      if (out_npz.empty()) throw std::invalid_argument("edit requires --out <path.npz>");

      const CalibratedReference ref = build_calibrated_reference(seq, robot, true);
      const IkResult ik = solve_stage1_ik(robot, ref);
      json rep = {{"robot", robot.name}, {"mode", mode}, {"fps", seq.fps}};

      if (mode == "jump_higher") {
        const double scale = std::stod(get_arg(args, "--scale", "1.6"));
        const JumpHigherResult jr =
            edit_jump_higher(robot, ik.q_pin, seq.contacts, seq.fps, scale);
        const Eigen::MatrixXd V = stack_vecs(jr.kdto.v);
        const Eigen::MatrixXd A = stack_vecs(jr.kdto.a);
        const Eigen::MatrixXd Tau = stack_vecs(jr.kdto.tau_j);
        const Eigen::MatrixXd W = stack_wrenches(jr.kdto.w_l, jr.kdto.w_r);
        save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, jr.kdto.q_htmr,
                       &V, &A, &Tau, &W, &jr.edited_contacts);
        rep["scale_requested"] = jr.scale_requested;
        rep["orig_apex_com_z"] = jr.orig_apex_com_z;
        rep["edited_ref_apex_com_z"] = jr.edited_ref_apex_com_z;
        rep["kdto_apex_com_z"] = jr.kdto_apex_com_z;
        rep["com_excursion_ratio"] = jr.com_excursion_ratio;
        rep["orig_flight_frames"] = jr.orig_flight_frames;
        rep["resampled_flight_frames"] = jr.resampled_flight_frames;
        rep["kdto"] = kdto_metrics_json(jr.kdto.metrics);
      } else if (mode == "connect_standing") {
        const std::size_t prep =
            static_cast<std::size_t>(std::stoul(get_arg(args, "--prepend", "15")));
        const std::size_t appd =
            static_cast<std::size_t>(std::stoul(get_arg(args, "--append", "15")));
        const ConnectMotionsResult cr =
            edit_connect_standing(robot, ik.q_pin, seq.contacts, seq.fps, prep, appd);
        const Eigen::MatrixXd V = stack_vecs(cr.kdto.v);
        const Eigen::MatrixXd A = stack_vecs(cr.kdto.a);
        const Eigen::MatrixXd Tau = stack_vecs(cr.kdto.tau_j);
        const Eigen::MatrixXd W = stack_wrenches(cr.kdto.w_l, cr.kdto.w_r);
        save_spark_npz(out_npz, robot.name, seq.fps, robot.actuated_joint_names, cr.kdto.q_htmr,
                       &V, &A, &Tau, &W, &cr.spliced_contacts);
        rep["prepend_stand_frames"] = cr.prepend_stand_frames;
        rep["append_stand_frames"] = cr.append_stand_frames;
        rep["raw_boundary_vel_jump"] = cr.raw_boundary_vel_jump;
        rep["kdto_max_acc"] = cr.kdto_max_acc;
        rep["kdto"] = kdto_metrics_json(cr.kdto.metrics);
      } else {
        throw std::invalid_argument("Unknown edit --mode: " + mode);
      }

      const std::string out_rep = get_arg(args, "--out-report");
      if (!out_rep.empty()) write_json_file(out_rep, rep);
      std::cout << rep.dump(2) << "\n";
      return 0;
    }

    if (subcmd == "eval") {
      const CalibratedReference ref_uncal = build_calibrated_reference(seq, robot, false);
      const IkResult ik_uncal = solve_stage1_ik(robot, ref_uncal);

      const CalibratedReference ref_cal = build_calibrated_reference(seq, robot, true);
      const IkResult ik_cal = solve_stage1_ik(robot, ref_cal);
      const KtoTrajectory kto = solve_stage2a_kto(robot, ik_cal.q_pin, seq.contacts, seq.fps);
      const IdQpTrajectory id = solve_stage2b_id_qp(robot, kto, seq.contacts);
      const KdtoTrajectory kdto =
          solve_stage2c_kdto(robot, ik_cal.q_pin, kto, id, seq.contacts);

      json rep = {
          {"robot", robot.name},
          {"frames", seq.num_frames},
          {"fps", seq.fps},
          {"ik_uncalibrated", ik_metrics_json(ik_uncal.metrics)},
          {"ik_calibrated", ik_metrics_json(ik_cal.metrics)},
          {"kto", kto_metrics_json(kto.metrics)},
          {"kto_tracking", ik_metrics_json(evaluate_kinematic_tracking(
                               robot, ref_cal, kto.q_pin, kto.metrics.solve_seconds))},
          {"id_qp", id_metrics_json(id.metrics)},
          {"kdto", kdto_metrics_json(kdto.metrics)},
          {"kdto_tracking", ik_metrics_json(evaluate_kinematic_tracking(
                                robot, ref_cal, kdto.q_pin, kdto.metrics.solve_seconds))},
      };
      const std::string out_rep = get_arg(args, "--out-report");
      if (!out_rep.empty()) write_json_file(out_rep, rep);
      std::cout << rep.dump(2) << "\n";
      return 0;
    }

    throw std::invalid_argument("Unknown subcommand: " + subcmd);
  } catch (const std::exception& e) {
    std::cerr << "spark-native error: " << e.what() << "\n";
    return 1;
  }
}
