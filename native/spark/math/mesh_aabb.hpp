#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <filesystem>

namespace htmr::spark {

struct MeshAabb {
  Eigen::Vector3d min_pt = Eigen::Vector3d::Zero();
  Eigen::Vector3d max_pt = Eigen::Vector3d::Zero();
  std::size_t vertex_count = 0;

  Eigen::Vector3d center() const { return 0.5 * (min_pt + max_pt); }
  Eigen::Vector3d half_extents() const { return 0.5 * (max_pt - min_pt); }
};

struct FootSupportBox {
  // Half-length X (along foot x) and half-width Y (along foot y), in meters,
  // plus local center offset of the rectangular support patch in ankle frame.
  double half_length_x = 0.08;
  double half_width_y = 0.035;
  Eigen::Vector3d sole_center_in_ankle = Eigen::Vector3d::Zero();
  MeshAabb raw_aabb;
};

MeshAabb compute_mesh_aabb(const std::filesystem::path& mesh_path);
FootSupportBox extract_foot_support_box(const std::filesystem::path& mesh_path,
                                        double sole_offset_z);

}  // namespace htmr::spark
