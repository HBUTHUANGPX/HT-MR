#pragma once
#include "robot_composition.hpp"
#include "emr/locomotion/runner.hpp"
#include <memory>

namespace htmr::emr::hoi {
// Original order: palms/head/object are world coordinates, palms RIGHT, LEFT.
// Arm/knee smoothing channels are LEFT, RIGHT. Finger columns are robot q order.
enum class BodyFingerMode { Frozen, Track, Joint };
struct BodyStageOptions {
  BodyFingerMode finger_mode=BodyFingerMode::Frozen;
  int steps_per_frame=3, pass1_steps=1, track_steps=2, floor_sphere_rows=16;
  int sc_small_block=16, joint_obj_rows=24, contact_ramp=10;
  bool init_contact_lock=false;
  double palm_pos_weight=300, palm_rot_weight=100, palm_gain=-1;
  double head_pin_pos_weight=1000, head_pin_rot_weight=300;
  double floor_rows_safe_m=.03, sc_select_m=.05, sc_narrow_m=.02;
  std::optional<double> sc_hand_hand_margin_m=-.003;
  double track_w_joint=300, track_w_pelvis=1000, track_palm_scale=1;
  double joint_w_finger=10, joint_w_finger_vel=3, joint_w_pad=300, track_w_finger=30;
  double joint_obj_allow_mm=2, joint_obj_gain=10, joint_obj_penalty=-1;
  bool joint_obj_fingers_only=true, joint_obj_finger_columns=true;
  double joint_smooth_finger_acc=.3, joint_smooth_finger_prior=5;
  int smooth_iters=4, smooth_active_rounds=3;
  double smooth_w_acc=1.4, smooth_w_pelvis_acc=8, smooth_w_rot_acc=1;
  double smooth_w_palm_mm=3, smooth_w_palm_deg=3, smooth_w_foot_mm=5;
  double smooth_w_swing_mm=.3, smooth_w_prior=5, smooth_prior_waist=40, smooth_prior_base_rot=40;
  double smooth_w_pelvis_mm=1, smooth_w_vel=0, smooth_w_trunk_deg=10;
  double smooth_w_arm_dir_cm=2, smooth_w_floor_mm=30, smooth_w_self_mm=1;
  double smooth_sc_bind_m=.002, smooth_sc_palm_scale=1, smooth_damping=30;
  bool smooth_hip_centre=true;
  double smooth_w_knee_deg=2, knee_sigma_frames=2;
  ElbowSchedule elbow{5,.3,0,0,2,2};
  double smooth_w_head_mm=10, smooth_w_head_vel=200;
  double smooth_head_still_mps=.05, smooth_head_moving_mps=.10, smooth_head_still_arm_acc=1.1;
  static BodyStageOptions from_config(const umr::Value&);
};
struct BodyStageBindings {
  std::array<std::string,2> wrist_links, foot_links;
  std::array<Pose,2> palm_mounts{Pose::Identity(),Pose::Identity()};
  std::array<std::vector<std::string>,2> hand_links;
  std::vector<int> finger_joints, fixed_joints; // actuated indices, excluding floating base
  std::string torso_link;
  Vec3 head_centre=Vec3::Zero();
  std::vector<std::string> hip_links;
  std::array<std::array<std::string,3>,2> arm_links; // shoulder, elbow, wrist
  Vector default_q;
  int root_target=0;
};
struct BodyPadTarget { std::string link; Vec3 local=Vec3::Zero(),target=Vec3::Zero(); double weight=0; };
struct BodyStageFrame {
  EngineFrame body;
  std::array<Pose,2> palms{Pose::Identity(),Pose::Identity()};
  Eigen::Vector2d palm_weights=Eigen::Vector2d::Ones();
  Vector fingers, fingers_track;
  Pose head=Pose::Identity(); double head_weight=0;
  std::vector<BodyPadTarget> pads;
  std::vector<Matrix> object_planes; // each convex part H x 4, world plane n.x+b
  std::optional<Eigen::Vector2d> pelvis_xy, hip_xy, knee_flex;
  std::optional<std::array<Mat3,2>> trunk_rotations;
  std::optional<std::array<std::array<Vec3,2>,2>> arm_directions;
  Eigen::Vector2d arm_direction_weights2=Eigen::Vector2d::Ones();
  std::optional<std::array<Vec3,2>> elbow_directions;
  std::optional<Mat3> elbow_torso;
  Eigen::Vector2d elbow_weights=Eigen::Vector2d::Ones();
  std::optional<Vec3> head_still_human; double head_still_weight=0;
};
struct BodyStageRawInput {
  HumanMotion body;
  ClipParams params;
  // T frames: raw palm/head/pad/object/finger channels. body member is filled
  // by the shared human preprocessing; no precomputed surface/locomotion solve.
  std::vector<BodyStageFrame> targets;
};
struct BodyStageDiagnostics {
  // Absent for stages not executed. Wall-clock seconds from steady_clock;
  // native kernels do not have a JIT compilation phase.
  std::optional<double> pass1_s, select_s, pass2_s, smooth_s, track_s;
  double solve_s=0, floor_rows_resolve_s=0;
  std::optional<int> init_iters, init_iters_pass2;
  // Legacy counters describe the most recent pass, the second counter is
  // contact-lock reconvergence, NOT the second collision pass.
  int initialization_iterations=0, second_initialization_iterations=0;
  int selected_pairs=0, broad_pairs=0, resolve_passes=0, smoothing_bind_frames=0;
  bool full_floor_rows=false;
  double floor_gap=std::numeric_limits<double>::infinity();
  std::vector<double> costs;
};
struct BodyStageResult { Matrix q; BodyStageDiagnostics info; };
struct BodyStageRows {
  TaskRows tasks; ConstraintRows constraints;
  Linearization reduced; std::vector<int> active;
};
// Stateful per-clip pair selection/floor fallback, matching original BodyStage.
// Safe to use different instances concurrently; a single instance is not reentrant.
class BodyStage {
public:
  BodyStage(RobotKinematics,EngineSettings,BodyStageBindings,BodyStageOptions={});
  BodyStage(RunnerOptions,const CombinedHoiRobot&,const umr::Value&,
            const Vec3& head_centre=Vec3::Zero(),std::span<const std::string> fixed_joints={});
  BodyStage(const LocomotionRunner&,const CombinedHoiRobot&,const umr::Value&,
            const Vec3& head_centre=Vec3::Zero(),std::span<const std::string> fixed_joints={});
  ~BodyStage(); BodyStage(BodyStage&&) noexcept; BodyStage& operator=(BodyStage&&) noexcept;
  std::vector<BodyStageFrame> frames(const BodyStageRawInput&) const;
  Matrix foot_weights(const HumanMotion&) const;
  // Reset adaptive constraints between clips while retaining immutable assets.
  void begin_clip();
  BodyStageResult solve(std::span<const BodyStageFrame>,double fps,bool second=true);
  BodyStageResult second_pass(std::span<const BodyStageFrame>,double fps,const Matrix& q1);
  BodyStageResult resolve(std::span<const BodyStageFrame>,double fps,const Matrix& previous);
  BodyStageResult smooth(const Matrix&,std::span<const BodyStageFrame>,const Matrix& foot_weights,double fps);
  BodyStageResult track(const Matrix&,std::span<const BodyStageFrame>,double fps);
  Matrix smooth_fingers(const Matrix&,double fps) const;
  std::vector<std::array<Pose,2>> palm_poses(const Matrix&) const;
  // Original trunk_joints order: pelvis/root link, then torso. FK rotations
  // of q, without human-target rotation offsets (body-only topology pass).
  std::vector<std::array<Mat3,2>> trunk_rotations(const Matrix& q) const;
  std::vector<unsigned char> select_pairs(const Matrix&);
  double floor_gap(const Matrix&) const;
  BodyStageRows linearize(const Vector&,const BodyStageFrame&,bool self_collision=false,
                          bool fingers_free=false,const Vector& previous_fingers=Vector()) const;
  const std::vector<int>& active_columns() const;
  const BodyStageBindings& bindings() const;
  const RobotKinematics& robot() const;
  const EngineSettings& settings() const;
  const umr::Value& normalized_config() const;
private:
  struct Impl; std::unique_ptr<Impl> impl_;
};
// Normalized original load_body_config plus BodyStage constructor overrides.
umr::Value load_hoi_body_config(const std::filesystem::path& config_root,
 const CombinedHoiRobot&,const umr::Value& full_config);
// Original _normal and _active_rows contracts, available for original fixture gates.
NormalBlock body_normal(const Matrix& J,const Vector& squared_weights,const Vector& residual);
NormalBlock body_active_rows(const Matrix& J,std::span<const unsigned char> active,double squared_weight,const Vector& residual);
} // namespace htmr::emr::hoi
