#pragma once
#include "umr/segments.hpp"
#include "umr/slots.hpp"
#include "umr/source_features.hpp"
namespace umr {
struct SmplSourceSetup {
  SmplMotion motion;
  std::vector<int32_t> frames;
  std::string sequence_key, template_name;
  std::vector<Float3> reference, template_vertices, template_joints;
  std::vector<Face> faces;
  MeshBinding binding;
  std::vector<int> parts, selected;
  std::vector<double> point_costs, normal_costs;
  SlotData robot_slots;
  SourceFeatureOptions options;
};
SmplSourceSetup prepare_smpl_source(Value &args,
                                    const std::filesystem::path &root);
Array unicode_strings(const std::vector<std::string> &);
Array unicode_scalar(const std::string &);
std::string unicode_scalar_text(const Array &);
} // namespace umr
