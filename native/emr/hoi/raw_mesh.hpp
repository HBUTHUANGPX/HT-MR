#pragma once
#include "object_stage.hpp"
#include <filesystem>
namespace htmr::emr::hoi {
struct RawMesh {
  Points vertices;
  std::vector<Eigen::Vector3i> faces;
};
// No vertex welding, sorting, or removal. PLY ASCII/both endian and OBJ
// vertices.
Points load_raw_mesh_vertices(const std::filesystem::path &);
// Untextured PLY / plain-index OBJ. UV seam remapping is explicitly
// unsupported.
RawMesh load_raw_mesh(const std::filesystem::path &);
} // namespace htmr::emr::hoi
