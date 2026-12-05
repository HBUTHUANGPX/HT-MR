#pragma once
#include "engine.hpp"
#include "umr/value.hpp"
namespace htmr::emr {
// Geometry has already been resolved with the original model's sphere owner,
// fixed-frame transforms, replacement rules, zero-pose margins and foot samples.
// This bridge does not fabricate those data from a config filename.
struct ResolvedEngineGeometry {
 std::vector<FloorSphere> floor_spheres;
 std::vector<LinkFloorPoints> floor_points,body_points;
 std::vector<Capsule> capsules;
 std::vector<CapsulePair> capsule_pairs;
 SphereCollisionGeometry sphere_collision;
 std::vector<EngineFoot> feet;
 bool floor_resolved=false,collision_resolved=false,feet_resolved=false;
};
EngineSettings configure_engine(const RobotKinematics&,const umr::Value& normalized_locomotion,
 const umr::Value& robot_config,double fps,const ResolvedEngineGeometry&,
 std::optional<bool> floor_enabled={},bool self_collision_enabled=true);
}
