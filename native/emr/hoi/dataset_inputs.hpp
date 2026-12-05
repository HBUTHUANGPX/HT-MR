#pragma once
#include "grab_input.hpp"
#include "umr/pickle.hpp"

namespace htmr::emr::hoi {
// All public geometry is in the original, unmirrored world frame, in metres.
// Hand slots are right=0, left=1. Mirrored MANO parameters are kept separately.
struct NativeHoiRawBody {
  std::string name;
  RawMesh mesh;
  std::vector<Pose> poses;
  std::optional<std::size_t> parent;
  umr::Value metadata = umr::Value::object();
};
struct NativeHoiBody {
  SmplxParams parameters;
  HumanMotion motion;
};
struct NativeHoiHand {
  NativeManoSequence world;
  NativeManoRest rest;
  ManoParameters reposing;
  ManoMatrix template_vertices;
  std::filesystem::path model;
  std::string template_name;
  bool reposing_mirrored = false;
  // Original annotation, including shape and quaternion representations.
  umr::Pickle raw;
};
struct NativeHoiContact {
  // A crop proximity mask is NOT a contact anchor mask. Absent annotations
  // remain absent; the production contact pipeline derives actual anchors.
  std::optional<std::vector<unsigned char>> labels;
  std::vector<unsigned char> crop_proximity;
  std::string label_source;
};
struct NativeHoiInput {
  std::string dataset, sequence;
  double fps = 30., source_fps = 30.;
  std::array<NativeHoiHand, 2> hands;
  std::optional<NativeHoiBody> body;
  RawMesh object_mesh;
  MeshClip object;
  // Includes every object/part, including nonselected HUMOTO objects.
  std::vector<NativeHoiRawBody> raw_bodies;
  std::vector<std::size_t> selected_bodies;
  ManoMatrix articulation;
  std::array<NativeHoiContact, 2> contacts;
  std::vector<int64_t> source_frames;
  std::vector<double> source_times;
  umr::Value model_mappings = umr::Value::object();
  umr::Value metadata = umr::Value::object();
  umr::Pickle raw_annotation;
};
struct NativeHoiInputOptions {
  double fps = 30., contact_pad_s = .5, crop_threshold = .010;
  std::optional<std::pair<int64_t, int64_t>> window;
  std::optional<std::size_t> max_frames;
  std::filesystem::path body_models, mano_models;
  bool load_body = true;
  std::optional<int> hand_side;
  std::string crop = "contact", contact_hands = "both";
  bool crop_with_window = false;
};
struct OakInk2Primitive {
  std::string id, sequence, object;
  int64_t start = 0, stop = 0;
  umr::Value metadata = umr::Value::object();
};
struct HumotoInputOptions : NativeHoiInputOptions {
  std::optional<std::string> object_name;
  bool arm_ik_to_mano = true;
};
NativeHoiInput load_arctic_hoi_input(const std::filesystem::path &root,
                                     const std::string &sequence,
                                     const NativeHoiInputOptions & = {});
std::array<NativeHoiHand, 2>
arctic_raw_hands(const std::filesystem::path &mano_npy,
                 const std::filesystem::path &mano_models,
                 const std::vector<int64_t> &source_frames,
                 std::optional<int> hand_side = {});
NativeHoiInput load_oakink2_hoi_input(const std::filesystem::path &root,
                                      const OakInk2Primitive &,
                                      const NativeHoiInputOptions & = {});
NativeHoiInput load_humoto_hoi_input(const std::filesystem::path &root,
                                     const std::string &sequence,
                                     const HumotoInputOptions & = {});
// Components are public for original-component oracle validation.
std::array<std::vector<Pose>, 2>
arctic_object_body_poses(const ManoMatrix &parameters);
std::array<RawMesh, 2>
arctic_object_mesh_parts(const RawMesh &metres,
                         std::span<const int64_t> vertex_labels);
std::vector<int64_t> dataset_source_frames(int64_t count, double source_fps,
                                           double target_fps, int64_t start,
                                           int64_t stop);
} // namespace htmr::emr::hoi
