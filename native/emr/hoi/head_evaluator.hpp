#pragma once
#include "head_avoidance.hpp"
#include "robot_composition.hpp"
#include <memory>
struct mjSpec_;
namespace htmr::emr::hoi {
class NativeHeadEvaluator {
public:
  ~NativeHeadEvaluator();
  NativeHeadEvaluator(NativeHeadEvaluator &&) noexcept;
  NativeHeadEvaluator &operator=(NativeHeadEvaluator &&) noexcept;
  NativeHeadEvaluator(const NativeHeadEvaluator &) = delete;
  const mjModel_ &model() const;
  const std::vector<int> &collision_geoms() const;
  const std::vector<int> &visual_geoms() const;
  const std::vector<int> &supplement_geoms() const;
  // Original robot_head: evaluation IDs followed by visual IDs (no resort).
  std::vector<int> ordered_head_geoms() const;
  // Enabled relation never silently returns an absent head.
  RobotHeadGeometry require_head(const std::string &torso,
                                 const std::string &mesh, const StandardHead &,
                                 const Landmarks & = {},
                                 const HeadAvoidanceOptions & = {}) const;

private:
  static NativeHeadEvaluator from_spec(mjSpec_ *, const umr::Value &);
  friend NativeHeadEvaluator
  compose_head_evaluator(const std::filesystem::path &,
                         const std::filesystem::path &,
                         const CombinedHoiRobot &);
  struct Impl;
  std::unique_ptr<Impl> impl_;
  explicit NativeHeadEvaluator(std::unique_ptr<Impl>);
  friend NativeHeadEvaluator load_head_evaluator(const std::filesystem::path &,
                                                 const umr::Value &);
};
// Load a raw MJCF/URDF evaluation model with original compiler/root/geom rules.
// For combined models, pass the actual combined evaluation model, never the
// kinematics-only URDF from compose_hoi_robot.
NativeHeadEvaluator load_head_evaluator(const std::filesystem::path &model,
                                        const umr::Value &humanoid_config);
// Build the actual evaluator in memory from raw body/hand assets.
NativeHeadEvaluator
compose_head_evaluator(const std::filesystem::path &config_root,
                       const std::filesystem::path &assets_root,
                       const CombinedHoiRobot &);
} // namespace htmr::emr::hoi
