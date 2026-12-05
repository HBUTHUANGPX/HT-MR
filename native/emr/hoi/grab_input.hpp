#pragma once
#include "grab_body.hpp"
#include "mano.hpp"
#include "object_geometry.hpp"
#include "raw_mesh.hpp"
namespace htmr::emr::hoi {
enum class HandTemplate { Auto, Subject, Mean };
struct GrabInputOptions {
  double fps = 30., contact_pad_s = .5;
  // An explicit source-frame window disables the contact crop, as
  // load_grab_hoi.
  std::optional<std::pair<int64_t, int64_t>> window;
  std::optional<size_t> max_frames;
  HandTemplate hand_template = HandTemplate::Auto;
  bool load_table = true;
  // Dexterous episodes need only MANO. Existing HOI callers keep full bodies
  // and both hands; an explicitly selected hand avoids the other MANO model.
  bool load_body = true;
  std::optional<int> hand_side;
  std::string crop = "contact", contact_hands = "both";
  bool crop_with_window = false;
};
struct GrabHoiInput {
  // right=0, left=1, both in the original world frame (left is unmirrored).
  std::array<NativeManoSequence, 2> hands;
  std::array<NativeManoRest, 2> rest_hands;
  // Preserve the source right-model/mirrored-left parameters for hand reposing.
  std::array<ManoParameters, 2> mano_inputs;
  std::array<ManoMatrix, 2> mano_templates;
  std::array<std::filesystem::path, 2> mano_models;
  std::array<std::string, 2> hand_template;
  SmplxParams body_params;
  HumanMotion body;
  RawMesh object_mesh;
  std::optional<RawMesh> table_mesh;
  MeshClip object;
  Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
      object_contact;
  // GRAB labels only, NOT inferred contact anchors or robot contact targets.
  std::array<std::vector<unsigned char>, 2> label_frames;
  std::vector<int64_t> source_frames;
  umr::Value meta = umr::Value::object();
};
GrabHoiInput load_grab_hoi_input(const std::filesystem::path &sequence,
                                 const std::filesystem::path &grab_root,
                                 const std::filesystem::path &model_root,
                                 const std::filesystem::path &mano_root,
                                 const GrabInputOptions & = {});
} // namespace htmr::emr::hoi
