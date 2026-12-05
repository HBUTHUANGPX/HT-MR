#pragma once
#include "pad_targets.hpp"
#include "object_geometry.hpp"
namespace htmr::emr::hoi {
struct HoiPadGeometry {
 std::vector<CollisionSphere> spheres;
 size_t right_count=0;
 std::vector<std::vector<Vec3>> palm_local;
 std::vector<Matrix> planes;
 std::vector<int> owners;
};
// Actual combined-robot FK at the solved fingers; object vertices remain in
// their own part frames. Optional convex pieces are indexed by object part.
HoiPadGeometry prepare_hoi_pad_geometry(const RobotKinematics&,const BodyStageBindings&,
 const SphereCollisionGeometry&,std::span<const BodyStageFrame>,const MeshClip&,
 int max_planes=32,const std::vector<std::vector<Points>>& pieces={});
}
