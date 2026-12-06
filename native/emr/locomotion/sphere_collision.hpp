#pragma once
#include "sphere_floor.hpp"
namespace htmr::emr {
// Frax frame indices include six virtual floating-base frames. Fixed-world
// spheres follow every moving sphere in the flat array (frame == -1).
struct CollisionSphere {
 std::string link;
 Eigen::Vector3d center;
 double radius=0.;
 int frame=5,slot=0;
 bool fixed_world=false;
 int link_id=-1;
};
struct SpherePair { int a,b; double tolerance=0.,margin=0.; };
struct SphereCollisionBlock {
 int a,b;
 std::vector<double> offsets;
 std::vector<int> pair_index;
};
// Eager and jitted original rows have different rounding boundaries.
// Compiled remains the production default.
enum class SphereCollisionContext { Compiled, EagerLinux };
struct SphereCollisionGeometry {
 std::vector<CollisionSphere> spheres;
 std::vector<SpherePair> pairs;
 int width=0;
 std::vector<SphereCollisionBlock> blocks;
 SphereCollisionContext context=SphereCollisionContext::Compiled;
};
struct SphereCollisionRows {
 ConstraintRows rows;
 std::vector<int> selected; // Original frax sc_pairs indices, in emitted row order.
 Eigen::VectorXd clearance; // Recomputed clearance of the selected pairs.
};
// Original eager rows materialize quaternion arithmetic before FK.
RobotPose sphere_collision_eager_pose(const RobotKinematics&,const Eigen::VectorXd&);
// Only links selection needs blocks; rejects fixed-world spheres / same-frame pairs.
void prepare_sphere_collision_blocks(SphereCollisionGeometry&);
Eigen::VectorXd sphere_collision_distances(const RobotKinematics&,const RobotPose&,const SphereCollisionGeometry&);
SphereCollisionRows sphere_collision_rows(const RobotKinematics&,const RobotPose&,
 const SphereCollisionGeometry&,bool links,int max_rows=-1,double gain=10.,
 double penalty=1e6,int pairs_per_link=1,int multi_links=-1);
}
