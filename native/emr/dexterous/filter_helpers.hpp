#pragma once
#include "trajectory_filter.hpp"
#include <array>
#include <vector>
namespace htmr::emr::dexterous {
using ContactMask = std::vector<bool>;
struct SmoothedPose {
  MovingFrame frame;
  double replaced_fraction = 0;
};
SmoothedPose smooth_pose(const MovingFrame &, int window, int order = 3,
                         const MovingFrame *reference = nullptr,
                         const ContactMask *held = nullptr, double spike_k = 4,
                         double floor_deg = 3, double floor_mm = 2,
                         int iterations = 2);
// keypoints is T x 63, flattening the original T x 21 x 3 array by joint.
Eigen::VectorXd follow_weight(const MovingFrame &, const MovingFrame &,
                              const Eigen::MatrixXd &keypoints,
                              const ContactMask &,
                              std::array<double, 2> gate = {1, 3},
                              std::array<double, 2> ratio = {.6, 1.2},
                              int erode = 9);
MovingFrame blend_pose(const MovingFrame &, const MovingFrame &,
                       const Eigen::VectorXd &);
Eigen::MatrixXd contact_blend(const Eigen::MatrixXd &, const Eigen::MatrixXd &,
                              const ContactMask &, int window);
} // namespace htmr::emr::dexterous
