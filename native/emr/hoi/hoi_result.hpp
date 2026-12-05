#pragma once
#include "object_stage.hpp"
#include "umr/array.hpp"
#include "umr/value.hpp"
#include <filesystem>
namespace htmr::emr::hoi {
struct HoiResult {
 std::string robot,method="hand_first",clip;
 double fps=30,object_scale=1,table_scale=1;
 Matrix q;
 std::vector<std::string>joint_names,part_names;
 std::vector<Pose>object_poses;
 std::vector<std::vector<Pose>>part_poses; // part then frame
 std::optional<std::vector<Pose>>table_poses;
 std::vector<int64_t>frames;
 umr::Value timing=umr::Value::object(),diagnostics=umr::Value::object(),meta=umr::Value::object();
 umr::Cache extra;
};
// Original HOIResult.save schema, with native NPZ encoding and atomic NPZ
// replacement. Absolute metadata paths and malformed frame arrays are rejected.
std::filesystem::path save_hoi_result(const std::filesystem::path&,const HoiResult&);
}
