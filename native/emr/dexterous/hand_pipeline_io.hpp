#pragma once
#include "hand_pipeline.hpp"
#include "umr/value.hpp"
#include <filesystem>
namespace htmr::emr {
// Original dexterous q_<method>, anchors_* and Unicode JSON metadata schema.
void save_hand_pipeline_npz(const std::filesystem::path&,const HandPipelineResult&,
    double fps,const std::string& method,const umr::Value& metadata,
    const umr::Value& anchor_metadata=umr::Value::object(),
    const Eigen::MatrixXd* left_robot=nullptr);
}
