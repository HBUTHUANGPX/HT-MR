#pragma once
#include <Eigen/Core>
namespace htmr::emr {
Eigen::VectorXd dexterous_prior_scale(const Eigen::MatrixXd&initial,double velocity_cap,double low,double high);
Eigen::VectorXd dexterous_follow_cap(const Eigen::MatrixXd&initial,double velocity_cap,double follow);
Eigen::VectorXd dexterous_free_weight(const Eigen::ArrayXX<bool>&active,int ramp);
Eigen::MatrixXd dexterous_contact_joint_weight(Eigen::Index frames,Eigen::Index joints,double weight);
int dexterous_plane_bucket(int planes);
}
