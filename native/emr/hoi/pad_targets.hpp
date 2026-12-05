#pragma once
#include "body_stage.hpp"
namespace htmr::emr::hoi {
using HoiWorldPlanes=std::vector<std::vector<Matrix>>;
HoiWorldPlanes hoi_world_planes(const std::vector<Matrix>& local,
 std::span<const int> owners,const std::vector<std::vector<Pose>>& part_poses);
struct HoiPadSelection {
 std::vector<int> sphere_indices,sides;
 std::vector<std::vector<Vec3>> palm_local;
 Matrix weights;
};
// Flat hand sphere layout is RIGHT then LEFT, retaining original evaluator order.
// palm_local[t][i] is computed from actual combined-robot FK at its floating
// solution fingers. Selection and target attachment preserve original order.
HoiPadSelection select_hoi_pads(const std::vector<std::vector<Vec3>>& palm_local,
 std::span<const double> radii,size_t right_count,const std::array<std::vector<Pose>,2>& palms,
 const Matrix& contact_blend,const Matrix& blend,const HoiWorldPlanes&,
 int count=8,double near=.005,double far=.025,double sigma=2.);
void attach_hoi_pads(std::vector<BodyStageFrame>&,const HoiPadSelection&,
 const std::vector<CollisionSphere>& flat_hand_spheres,
 const std::array<std::vector<Pose>,2>& near_palms,const HoiWorldPlanes&,
 std::span<const Pose> feedback={},std::span<const Vec3> hold={},bool set_weights=true);
}
