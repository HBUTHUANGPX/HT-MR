#pragma once
#include <Eigen/Core>
#include <vector>
namespace htmr::emr {
using FootTrack=std::vector<std::vector<Eigen::Vector3d>>;
std::vector<std::vector<bool>> foot_contacts(const FootTrack&ankle,const FootTrack&toe,double fps,double percentile,double height_margin,double speed_threshold);
Eigen::MatrixXd stance_targets(const Eigen::MatrixXd&xy,const std::vector<bool>&contact,int min_frames,int fade_frames,int settle_frames);
}
