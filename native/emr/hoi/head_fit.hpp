#pragma once
#include "object_stage.hpp"
#include <map>
namespace htmr::emr::hoi {
using Landmarks = std::map<std::string, Vec3>;
struct StandardHead {
  Landmarks points;
  Vec3 box_min, box_max;
  double eye_distance = 0;
};
double neck_cut(const Vector& up, const Vector& side, double lower_fraction = .5, double band = .01);
Vec3 to_robot_axes(const Vec3&);
// Neutral SMPL-X model arrays; loading/licensing/model identity stay with the caller.
StandardHead standard_head(const Matrix& vertices, const Matrix& joints, const Matrix& lbs_weights);
Landmarks fit_head_points(std::span<const Vec3> robot_mesh_in_torso, const StandardHead&);
// Explicit robot labels override the geometric fallback, point by point.
Landmarks head_landmarks(const Landmarks& fitted, const Landmarks& explicit_labels);
Points human_head_points(const StandardHead&, std::span<const std::string> names,
    const Vec3& head_position, const Mat3& head_rotation, const Vec3& rest_head,
    const Vec3& rest_left_eye, const Vec3& rest_right_eye);
}
