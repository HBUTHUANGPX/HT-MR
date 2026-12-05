#pragma once
#include "../config/registry.hpp"
#include "../hoi/grab_input.hpp"
#include "../hoi/hoi_result.hpp"
#include "../io/result.hpp"
namespace htmr::emr::vis {
struct DisplayPart {
  hoi::RawMesh mesh;
  std::vector<hoi::Pose> poses;
};
struct HoiDisplayInput {
  HumanMotion body;
  std::array<hoi::NativeManoSequence, 2> hands;
  std::vector<DisplayPart> parts;
  std::vector<hoi::Pose> object_poses;
  std::optional<hoi::RawMesh> table_mesh;
  std::optional<std::vector<hoi::Pose>> table_poses;
  std::string dataset;
};
HumanMotion load_human_source(const LocomotionResult &, const EmrRoots &,
                              const std::filesystem::path &repo,
                              const std::filesystem::path &body_models);
HoiDisplayInput load_hoi_display(const hoi::HoiResult &, const EmrRoots &,
                                 const std::filesystem::path &repo);
} // namespace htmr::emr::vis
