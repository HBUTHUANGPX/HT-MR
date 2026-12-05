#pragma once
#include "cost_rows.hpp"
namespace htmr::emr {
using HandCapsuleTrajectory=std::vector<std::vector<DexterousOtherCapsule>>;
double hand_segment_distance(const Eigen::Vector3d&,const Eigen::Vector3d&,const Eigen::Vector3d&,const Eigen::Vector3d&);
Eigen::VectorXd hand_capsule_gap_mm(const HandCapsuleTrajectory&,const HandCapsuleTrajectory&);
HandCapsuleTrajectory hand_other_constraints(const HandCapsuleTrajectory& own,const HandCapsuleTrajectory& other,double margin_mm);
std::vector<bool> hand_pair_window(const Eigen::VectorXd& gap_mm,double margin_mm,double slack_mm,int pad);
}
