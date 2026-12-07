#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace htmr::common {

inline const Eigen::Matrix3d Y_UP_TO_Z_UP =
    (Eigen::Matrix3d() << 1, 0, 0, 0, 0, -1, 0, 1, 0).finished();
inline constexpr double CM_TO_M = 0.01;

struct ParsedBvh {
  std::vector<std::string> names;
  std::vector<int> parents;
  std::vector<Eigen::Vector3d> offsets;
  std::vector<std::vector<std::string>> channels;
  double frame_time = 0.0;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> motion;
};

struct BvhMotion {
  std::vector<std::string> names;
  std::vector<int> parents;
  std::vector<Eigen::Vector3d> offsets;
  std::vector<Eigen::Vector3d> pos;
  std::vector<Eigen::Matrix3d> rot;
  double fps = 0.0;

  std::size_t num_frames() const { return names.empty() ? 0U : pos.size() / names.size(); }
  std::size_t index(const std::string& name) const;
  std::vector<Eigen::Vector3d> joint_pos(const std::string& name) const;
  std::vector<Eigen::Matrix3d> joint_rot(const std::string& name) const;
};

ParsedBvh parse_bvh(const std::filesystem::path& path);
BvhMotion load_bvh(const std::filesystem::path& path,
                   const Eigen::Matrix3d& to_world = Y_UP_TO_Z_UP, double scale = CM_TO_M,
                   int start = 0, std::optional<int> stop = {}, int step = 1);
std::pair<std::vector<std::string>, std::vector<Eigen::Vector3d>> bvh_fk(const std::string& text);

}  // namespace htmr::common
