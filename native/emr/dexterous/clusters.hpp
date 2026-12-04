#pragma once
#include <Eigen/Core>
#include <vector>
namespace htmr::emr {
struct Clusters {std::vector<std::vector<int>> members;std::vector<std::vector<bool>> mask;std::vector<Eigen::Vector3d> centres;std::vector<double> radii;std::vector<int> links;};
Clusters clusters_of(const std::vector<Eigen::Vector3d>&,const std::vector<int>&link,int size,int pad);
}
