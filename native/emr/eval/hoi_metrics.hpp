#pragma once
#include "emr/dexterous/bench_input.hpp"
#include "emr/hoi/grab_input.hpp"
#include "emr/hoi/hoi_result.hpp"
#include "hoi_geometry.hpp"

namespace htmr::emr::eval::hoi_eval {
// Loader-owned normalization. All raw data is in the original unmirrored human
// world and the cropped input frame order. Only dexterous[1] is mirrored.
struct HoiMetricInput {
  hoi::GrabHoiInput input;
  // Complete triangle meshes and human world poses, in evaluation part order.
  // Empty means the single input.object_mesh / input.object.object_poses body.
  std::vector<HandObjectBody> parts;
  std::vector<std::string> part_names;
  std::vector<std::string> tags;
  std::array<std::optional<DexterousBenchInput>, 2> dexterous;
  std::filesystem::path cache_root;
};
using FloatingReference = std::array<std::optional<Matrix>, 2>;
// Optional eager preparation for reuse across methods. Missing dexterous inputs
// are built from the loaded scenes; supplied grading anchors are never
// replaced.
void prepare_hoi_metric_input(HoiMetricInput &);
std::vector<unsigned char> anchor_contact_frames(const HandAnchors &);
// Rigid Eq18 uses mapped pads; articulated grid Eq18 uses raw active regions.
std::vector<unsigned char> eq18_contact_frames(const HandAnchors &,
                                               const std::vector<bool> &mapped,
                                               bool exact);
std::vector<unsigned char>
free_contact_frames(const std::vector<unsigned char> &, int margin);
// Area-weighted contact F1, a fraction (not percent). Human parts are 0..5,
// already mapped from MANO's 16 joint labels. Missing labels return null.
Json contact_f1(const std::vector<HandPoints> &robot_surface,
                const std::vector<int> &robot_parts,
                const std::vector<HandPoints> &human_vertices,
                const std::vector<Eigen::Vector3i> &human_faces,
                const std::vector<int> &human_parts,
                const std::vector<HandObjectBody> &, double tau);
Json evaluate_result(const hoi::HoiResult &, const HoiMetricInput &,
                     RobotContext &, const Json &config,
                     const FloatingReference &floating_ref = {},
                     bool allow_scaled_object = false, bool f1 = true,
                     bool dexterous = true);
// Small deterministic kernels are public for fixture-free regression tests.
Json hand_shape_errors(const std::vector<HandKeypoints> &robot,
                       const std::vector<HandKeypoints> &human);
std::vector<std::string> human_scene_rows(const Json &thresholds);
void guard_object_scale(Json &, const Json &thresholds, const std::string &clip,
                        double scale, bool allow = false);
} // namespace htmr::emr::eval::hoi_eval
