#pragma once
#include "constraints.hpp"
#include <optional>

namespace htmr::emr::hoi {
using Pose = Eigen::Matrix4d;
using Points = std::vector<Vec3>;
struct SceneMap {
  double scale = 1;
  Vec3 offset = Vec3::Zero();
  static SceneMap from_clip_params(double leg_scale, double upper_scale, double floor_dz);
  Vec3 point(const Vec3&) const;
  Pose pose(const Pose&) const;
};
struct ObjectPart {
  // Original hull_points(part), in mesh order. For a degenerate mesh use all vertices.
  // ObjectGeometry prepares this from raw meshes using native Qhull; callers
  // of this lower-level API may also supply already-prepared support vertices.
  Points support_vertices;
  std::vector<Pose> poses;
};
struct Table { Points vertices; std::vector<Pose> poses; };
struct ObjectClip {
  std::vector<Pose> object_poses;
  std::vector<ObjectPart> parts;
  std::optional<Table> table;
  double fps = 30;
};
struct RestHold {
  Points offsets;
  Vector weights;
  int runs = 0, frames = 0;
  double millimetres_max = 0;
};
Points lowest_vertices(const ObjectClip&, std::span<const Vec3> delta = {});
Vector lowest_points(const ObjectClip&);
Vector support_heights(const ObjectClip&, const SceneMap&, std::span<const Vec3> xy_points);
Vector support_lift(const ObjectClip&, const SceneMap&, std::span<const Vec3> delta, double lift_margin = 5e-4);
Points place_object(const ObjectClip&, const SceneMap&, double lift_margin = 5e-4);
std::vector<Pose> moved(std::span<const Pose>, std::span<const Vec3> delta);
ObjectClip rotated_clip(const ObjectClip&, std::span<const Pose> world_transforms);
std::optional<RestHold> rest_hold(const ObjectClip&, std::span<const Pose> robot_object_poses, double speed, int ramp = 4);
double distance_blend(double distance, double near, double far);
Vector contact_blend(std::span<const unsigned char> mask, int ramp);
}
