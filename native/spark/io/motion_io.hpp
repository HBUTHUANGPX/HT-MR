#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "spark/contracts/skeleton.hpp"

namespace htmr::spark {

bool has_smplx_model(const std::filesystem::path& smplx_model_dir = {});

SkeletonSequence load_human_sequence(const std::filesystem::path& motion_path,
                                     const std::filesystem::path& smplx_model_dir = {},
                                     std::optional<std::size_t> max_frames = std::nullopt);

void save_spark_npz(const std::filesystem::path& out_path, const std::string& robot_name,
                    double fps, const std::vector<std::string>& joint_names,
                    const Eigen::MatrixXd& qpos_htmr, const Eigen::MatrixXd* qvel = nullptr,
                    const Eigen::MatrixXd* qacc = nullptr, const Eigen::MatrixXd* torques = nullptr,
                    const Eigen::MatrixXd* wrenches = nullptr,
                    const FootContactSchedule* contacts = nullptr);

}  // namespace htmr::spark
