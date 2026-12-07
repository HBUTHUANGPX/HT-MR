#include "spark/math/mesh_aabb.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace htmr::spark {
namespace {

constexpr std::uint64_t kStlBinaryHeaderBytes = 80;
constexpr std::uint64_t kStlBinaryCountBytes = 4;
constexpr std::uint64_t kStlBinaryMinBytes = kStlBinaryHeaderBytes + kStlBinaryCountBytes;
constexpr std::uint64_t kStlBinaryTriangleStrideBytes = 50;
static_assert(kStlBinaryMinBytes == 84);

constexpr double kMinFootHalfExtentM = 1e-3;

MeshAabb from_vertices(const std::vector<Eigen::Vector3d>& verts) {
  if (verts.empty()) {
    throw std::runtime_error("Mesh contains zero vertices");
  }
  MeshAabb box;
  box.min_pt = Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
  box.max_pt = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
  for (const auto& v : verts) {
    box.min_pt = box.min_pt.cwiseMin(v);
    box.max_pt = box.max_pt.cwiseMax(v);
  }
  box.vertex_count = verts.size();
  return box;
}

MeshAabb load_stl_aabb(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  if (!in) throw std::runtime_error("Cannot open STL mesh: " + path.string());
  const auto file_size = static_cast<std::uint64_t>(in.tellg());
  if (file_size >= kStlBinaryMinBytes) {
    in.seekg(static_cast<std::streamoff>(kStlBinaryHeaderBytes), std::ios::beg);
    std::uint32_t tri_count = 0;
    in.read(reinterpret_cast<char*>(&tri_count), sizeof(tri_count));
    const std::uint64_t expected_size =
        kStlBinaryMinBytes + kStlBinaryTriangleStrideBytes * static_cast<std::uint64_t>(tri_count);
    if (in && expected_size == file_size && tri_count > 0) {
      std::vector<Eigen::Vector3d> verts;
      verts.reserve(static_cast<std::size_t>(tri_count) * 3);
      for (std::uint32_t t = 0; t < tri_count; ++t) {
        float buf[12]{};
        std::uint16_t attr = 0;
        in.read(reinterpret_cast<char*>(buf), sizeof(buf));
        in.read(reinterpret_cast<char*>(&attr), sizeof(attr));
        for (int k = 1; k <= 3; ++k) {
          verts.emplace_back(buf[3 * k + 0], buf[3 * k + 1], buf[3 * k + 2]);
        }
      }
      return from_vertices(verts);
    }
  }
  // ASCII STL fallback
  in.clear();
  in.seekg(0, std::ios::beg);
  std::vector<Eigen::Vector3d> verts;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    std::string tok;
    ss >> tok;
    if (tok == "vertex") {
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (ss >> x >> y >> z) verts.emplace_back(x, y, z);
    }
  }
  return from_vertices(verts);
}

MeshAabb load_obj_aabb(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("Cannot open OBJ mesh: " + path.string());
  std::vector<Eigen::Vector3d> verts;
  std::string line;
  while (std::getline(in, line)) {
    if (line.size() >= 2 && line[0] == 'v' && std::isspace(static_cast<unsigned char>(line[1]))) {
      std::istringstream ss(line.substr(2));
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (ss >> x >> y >> z) verts.emplace_back(x, y, z);
    }
  }
  return from_vertices(verts);
}

}  // namespace

MeshAabb compute_mesh_aabb(const std::filesystem::path& mesh_path) {
  auto ext = mesh_path.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (ext == ".stl") return load_stl_aabb(mesh_path);
  if (ext == ".obj") return load_obj_aabb(mesh_path);
  throw std::invalid_argument("Unsupported mesh extension for AABB: " + mesh_path.string());
}

FootSupportBox extract_foot_support_box(const std::filesystem::path& mesh_path,
                                        double sole_offset_z) {
  FootSupportBox out;
  out.raw_aabb = compute_mesh_aabb(mesh_path);
  const Eigen::Vector3d half = out.raw_aabb.half_extents();
  const Eigen::Vector3d ctr = out.raw_aabb.center();
  out.half_length_x = std::max(half.x(), kMinFootHalfExtentM);
  out.half_width_y = std::max(half.y(), kMinFootHalfExtentM);
  out.sole_center_in_ankle = Eigen::Vector3d(ctr.x(), ctr.y(), sole_offset_z);
  return out;
}

}  // namespace htmr::spark
