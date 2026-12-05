#pragma once
#include "dataset_inputs_gltf.hpp"
namespace htmr::emr::hoi {
// Raw Y-up Mixamo scene, prior to the original fitted SMPL-X/MANO transfer.
// This intermediate is not a substitute for NativeHoiInput.
struct DatasetMixamoClip {
  std::string name;
  double fps = 30.;
  std::vector<double> times;
  std::vector<std::string> joint_names;
  DatasetGlbTransforms joint_global, globals_all;
  std::vector<Pose> joint_bind;
  std::vector<NativeHoiRawBody> objects;
  std::shared_ptr<DatasetGlbScene> scene;
};
DatasetMixamoClip read_humoto_raw(const std::filesystem::path &root,
                                  const std::string &sequence,
                                  double fps = 30.);
} // namespace htmr::emr::hoi
