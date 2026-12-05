#pragma once
#include "object_stage.hpp"
namespace htmr::emr::hoi {
Mat3 rotation_vector_matrix(const Vec3&);
Mat3 fractional_rotation(const Mat3&,double fraction);
std::vector<Pose> smooth_object_poses(std::span<const Pose>, double sigma_frames);
std::vector<Mat3> blend_rotations(std::span<const Mat3> from, std::span<const Mat3> to,
                                 const Vector& fraction);
std::vector<Pose> smooth_off_contact(std::span<const Pose>, std::span<const unsigned char> contact,
                                    int ramp, double position_sigma, double rotation_sigma);
}
