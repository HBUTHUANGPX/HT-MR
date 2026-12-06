#pragma once
#include <Eigen/Core>
#include <filesystem>
#include <map>
#include <string>

namespace htmr::emr::data {
// Fixed LAFAN1 frame changes, including the ankle's 20 degree foot pitch.
const std::map<std::string, Eigen::Matrix3d> &lafan_soma_pre();
std::map<std::string, Eigen::Vector3d>
lafan_soma_virtual_rest(const std::filesystem::path &path);
int lafan_soma_main(int argc, char **argv);
} // namespace htmr::emr::data
