#pragma once
#include "emr/dexterous/object_parts.hpp"
#include "emr/dexterous/hand_float_fk.hpp"
namespace htmr::emr::hoi {
// Original coupled pass: one convex surface hull per other-hand link, using
// the original float32 Torch FK and opposite-hand scene reflection.
std::vector<HandObjectConvexBody> floating_hand_obstacles(const DexterousHandModel&,
 const Eigen::MatrixXd& other_q,const Eigen::Matrix3d& local_mirror);
// Inflate only the hand's active planes; padding planes remain inert. This
// boundary follows original ConvexPartsObject's post-construction inflation.
void inflate_floating_obstacles(std::vector<DexterousHandFrame>&,
 const HandObjectPartsTrace&,size_t object_bodies,int plane_width,double grow_m);
}
