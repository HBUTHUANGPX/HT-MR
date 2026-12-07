#pragma once

#include <cstddef>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>

#include "spark/contracts/options.hpp"
#include "spark/contracts/skeleton.hpp"
#include "spark/contracts/trajectory.hpp"
#include "spark/core/robot_spec.hpp"

namespace htmr::spark {

enum class PipelineStage {
  Ik,
  Kto,
  Id,
  Kdto,
};

enum class EditMode {
  JumpHigher,
  ConnectStanding,
};

PipelineStage parse_pipeline_stage(const std::string& stage_name);
const char* pipeline_stage_name(PipelineStage stage);
EditMode parse_edit_mode(const std::string& mode_name);

struct MotionSliceSpec {
  std::filesystem::path motion_path;
  std::filesystem::path smplx_dir;
  std::size_t start_frame = 0;
  std::optional<std::size_t> frame_count;
  std::size_t stride = 1;

  void validate() const;
};

struct CalibrateRequest {
  MotionSliceSpec slice;
  std::filesystem::path out_urdf;
  std::filesystem::path out_report;
};

struct RetargetRequest {
  MotionSliceSpec slice;
  PipelineStage stage = PipelineStage::Kdto;
  bool enable_calibration = true;
  std::filesystem::path out_npz;
  std::filesystem::path out_report;
  IkOptions ik_opts{};
  KtoOptions kto_opts{};
  IdQpOptions id_opts{};
  KdtoOptions kdto_opts{};
};

struct BatchRequest {
  std::filesystem::path in_dir;
  std::filesystem::path out_dir;
  std::filesystem::path smplx_dir;
  std::size_t start_frame = 0;
  std::optional<std::size_t> frame_count;
  std::size_t stride = 1;
  PipelineStage stage = PipelineStage::Kdto;
  bool enable_calibration = true;
  bool continue_on_error = false;
  std::filesystem::path out_report;
};

struct EditRequest {
  MotionSliceSpec slice;
  EditMode mode = EditMode::JumpHigher;
  double jump_scale = 1.6;
  std::size_t prepend_frames = 15;
  std::size_t append_frames = 15;
  std::filesystem::path out_npz;
  std::filesystem::path out_report;
};

struct EvalRequest {
  MotionSliceSpec slice;
  std::filesystem::path out_report;
};

struct BatchExecutionOutcome {
  nlohmann::json report;
  std::size_t failed_count = 0;
};

SkeletonSequence load_sliced_sequence(const MotionSliceSpec& spec);
nlohmann::json execute_calibrate(const RobotSpec& robot, const CalibrateRequest& req);
nlohmann::json execute_retarget(const RobotSpec& robot, const RetargetRequest& req,
                                StageObserver* observer = nullptr);
BatchExecutionOutcome execute_batch(const RobotSpec& robot, const BatchRequest& req,
                                    StageObserver* observer = nullptr);
nlohmann::json execute_edit(const RobotSpec& robot, const EditRequest& req);
nlohmann::json execute_eval(const RobotSpec& robot, const EvalRequest& req,
                            StageObserver* observer = nullptr);

}  // namespace htmr::spark
