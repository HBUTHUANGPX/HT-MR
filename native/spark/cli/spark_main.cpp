#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "spark/core/robot_spec.hpp"
#include "spark/service/workflows.hpp"

namespace fs = std::filesystem;

namespace {

constexpr const char* kSparkVersion =
    "spark-native 3.0.1 (HT-MR v3.0.1 native SPARK Stage 1 & Stage 2)";

std::string get_arg(std::span<const std::string> args, std::string_view flag,
                    std::string_view def = "") {
  for (std::size_t i = 0; i + 1 < args.size(); ++i) {
    if (args[i] == flag) return args[i + 1];
  }
  return std::string(def);
}

bool has_flag(std::span<const std::string> args, std::string_view flag) {
  for (const auto& a : args) {
    if (a == flag) return true;
  }
  return false;
}

std::string resolve_robot_target(std::span<const std::string> args) {
  if (const std::string target = get_arg(args, "--target"); !target.empty()) {
    return target;
  }
  return get_arg(args, "--robot", "unitree_g1");
}

fs::path resolve_smplx_dir(std::span<const std::string> args) {
  if (std::string explicit_dir = get_arg(args, "--smplx-dir"); !explicit_dir.empty()) {
    return explicit_dir;
  }
  if (const char* env_s = std::getenv("SPARK_BODY_MODELS_DIR"); env_s && *env_s) {
    return env_s;
  }
  if (const char* env_e = std::getenv("EMR_BODY_MODELS_DIR"); env_e && *env_e) {
    return env_e;
  }
  return {};
}

htmr::spark::MotionSliceSpec parse_slice_spec(std::span<const std::string> args) {
  htmr::spark::MotionSliceSpec spec;
  spec.motion_path = get_arg(args, "--motion");
  spec.smplx_dir = resolve_smplx_dir(args);
  if (const std::string s = get_arg(args, "--start"); !s.empty()) {
    spec.start_frame = static_cast<std::size_t>(std::stoul(s));
  }
  if (const std::string f = get_arg(args, "--frames"); !f.empty()) {
    spec.frame_count = static_cast<std::size_t>(std::stoul(f));
  }
  if (const std::string st = get_arg(args, "--stride"); !st.empty()) {
    spec.stride = static_cast<std::size_t>(std::stoul(st));
  }
  return spec;
}

void print_usage() {
  std::cout
      << kSparkVersion << "\n"
      << "Usage: spark-native <calibrate|retarget|batch|edit|eval> [options]\n\n"
      << "Subcommands:\n"
      << "  calibrate  --robot|--target <g1|piplus|json> --motion <file> [--out-urdf <human.urdf>] "
         "[--out-report <r.json>]\n"
      << "  retarget   --robot|--target <g1|piplus|json> --motion <file> [--stage ik|kto|id|kdto] "
         "--out <out.npz> [--out-report <r.json>]\n"
      << "  batch      --robot|--target <g1|piplus|json> --in-dir <dir> --out-dir <dir> [--stage "
         "ik|kto|id|kdto] [--out-report <r.json>]\n"
      << "  edit       --robot|--target <g1|piplus|json> --motion <file> --mode "
         "<jump_higher|connect_standing> --out <out.npz> [--out-report <r.json>]\n"
      << "  eval       --robot|--target <g1|piplus|json> --motion <file> [--out-report "
         "<bench.json>]\n\n"
      << "Common options:\n"
      << "  --target|--robot <id> Target robot name/alias or JSON spec path (default: unitree_g1)\n"
      << "  --repo <dir>          Repository/package root override\n"
      << "  --smplx-dir <dir>     SMPL-X model directory (contains SMPLX_NEUTRAL.npz)\n"
      << "  --start <frame>       Start frame index (default: 0)\n"
      << "  --frames <count>      Source frames to slice before striding\n"
      << "  --stride <step>       Frame subsampling stride (default: 1)\n"
      << "  --mu <coeff>          Override foot-ground Coulomb friction coefficient\n"
      << "  --no-calibration      Disable Stage 1 skeleton-parameter alignment (ablation)\n\n"
      << "Environment overrides:\n"
      << "  SPARK_CONFIG_DIR      Robot config directory (defaults to configs/spark or "
         "../share/htmr/configs/spark)\n"
      << "  SPARK_ASSETS_DIR      Robot URDF/mesh root directory (fallback: EMR_ASSETS_DIR)\n"
      << "  SPARK_BODY_MODELS_DIR SMPL-X model directory (fallback: EMR_BODY_MODELS_DIR)\n";
}

int dispatch_subcommand(std::string_view subcmd, const htmr::spark::RobotSpec& robot,
                        std::span<const std::string> args) {
  using namespace htmr::spark;

  if (subcmd == "calibrate") {
    CalibrateRequest req;
    req.slice = parse_slice_spec(args);
    req.out_urdf = get_arg(args, "--out-urdf");
    req.out_report = get_arg(args, "--out-report");
    std::cout << execute_calibrate(robot, req).dump(2) << "\n";
    return 0;
  }

  if (subcmd == "retarget") {
    RetargetRequest req;
    req.slice = parse_slice_spec(args);
    req.stage = parse_pipeline_stage(get_arg(args, "--stage", "kdto"));
    req.enable_calibration = !has_flag(args, "--no-calibration");
    req.out_npz = get_arg(args, "--out");
    req.out_report = get_arg(args, "--out-report");
    std::cout << execute_retarget(robot, req).dump(2) << "\n";
    return 0;
  }

  if (subcmd == "batch") {
    BatchRequest req;
    req.in_dir = get_arg(args, "--in-dir");
    req.out_dir = get_arg(args, "--out-dir");
    req.smplx_dir = resolve_smplx_dir(args);
    if (const std::string s = get_arg(args, "--start"); !s.empty()) {
      req.start_frame = static_cast<std::size_t>(std::stoul(s));
    }
    if (const std::string f = get_arg(args, "--frames"); !f.empty()) {
      req.frame_count = static_cast<std::size_t>(std::stoul(f));
    }
    if (const std::string st = get_arg(args, "--stride"); !st.empty()) {
      req.stride = static_cast<std::size_t>(std::stoul(st));
    }
    req.stage = parse_pipeline_stage(get_arg(args, "--stage", "kdto"));
    req.enable_calibration = !has_flag(args, "--no-calibration");
    req.continue_on_error = has_flag(args, "--continue-on-error");
    req.out_report = get_arg(args, "--out-report");
    const BatchExecutionOutcome out = execute_batch(robot, req);
    std::cout << out.report.dump(2) << "\n";
    return out.failed_count == 0 ? 0 : 2;
  }

  if (subcmd == "edit") {
    EditRequest req;
    req.slice = parse_slice_spec(args);
    req.mode = parse_edit_mode(get_arg(args, "--mode", "jump_higher"));
    req.jump_scale = std::stod(get_arg(args, "--scale", "1.6"));
    req.prepend_frames = static_cast<std::size_t>(std::stoul(get_arg(args, "--prepend", "15")));
    req.append_frames = static_cast<std::size_t>(std::stoul(get_arg(args, "--append", "15")));
    req.out_npz = get_arg(args, "--out");
    req.out_report = get_arg(args, "--out-report");
    std::cout << execute_edit(robot, req).dump(2) << "\n";
    return 0;
  }

  if (subcmd == "eval") {
    EvalRequest req;
    req.slice = parse_slice_spec(args);
    req.out_report = get_arg(args, "--out-report");
    std::cout << execute_eval(robot, req).dump(2) << "\n";
    return 0;
  }

  throw std::invalid_argument("Unknown subcommand: " + std::string(subcmd));
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2) {
      print_usage();
      return 1;
    }
    const std::string_view subcmd = argv[1];
    if (subcmd == "--help" || subcmd == "-h") {
      print_usage();
      return 0;
    }
    if (subcmd == "--version" || subcmd == "-V") {
      std::cout << kSparkVersion << "\n";
      return 0;
    }

    const std::vector<std::string> args(argv + 2, argv + argc);
    if (has_flag(args, "--help") || has_flag(args, "-h")) {
      print_usage();
      return 0;
    }

    const fs::path repo = get_arg(args, "--repo");
    htmr::spark::RobotSpec robot = htmr::spark::load_robot_spec(resolve_robot_target(args), repo);
    if (const std::string mu_s = get_arg(args, "--mu"); !mu_s.empty()) {
      robot.friction_mu = std::stod(mu_s);
      robot.validate();
    }

    return dispatch_subcommand(subcmd, robot, args);
  } catch (const std::exception& e) {
    std::cerr << "spark-native error: " << e.what() << "\n";
    return 1;
  }
}
