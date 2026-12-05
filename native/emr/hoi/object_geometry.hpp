#pragma once
#include "object_stage.hpp"
#include <memory>
namespace htmr::emr::hoi {
struct HullSupport {
  Points vertices;
  std::vector<std::size_t> indices; // ascending ORIGINAL mesh indices
  bool degenerate = false;
};
HullSupport hull_support(std::span<const Vec3> vertices);
struct MeshPart { Points vertices; std::vector<Pose> poses; };
struct MeshClip {
  std::vector<Pose> object_poses;
  std::vector<MeshPart> parts;
  std::optional<Table> table;
  double fps = 30;
};
// Immutable raw meshes, cached native hulls and original-vertex cKDTrees.
// The tree deliberately contains ALL vertices, including hull-interior vertices.
class ObjectGeometry {
public:
  explicit ObjectGeometry(MeshClip);
  ~ObjectGeometry();
  ObjectGeometry(ObjectGeometry&&) noexcept;
  ObjectGeometry& operator=(ObjectGeometry&&) noexcept;
  ObjectGeometry(const ObjectGeometry&) = delete;
  ObjectGeometry& operator=(const ObjectGeometry&) = delete;
  const ObjectClip& clip() const;
  const std::vector<HullSupport>& hulls() const;
  // Hand vertices are real world-space vertices; every fourth vertex is queried.
  // Empty mask means all frames; skipped/out-of-bound frames return +inf.
  Vector hand_distance(std::span<const Points> hand_vertices,
      std::span<const unsigned char> frames = {},
      double upper = std::numeric_limits<double>::infinity()) const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
