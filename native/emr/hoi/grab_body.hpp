#pragma once
#include "emr/human/smplx.hpp"
namespace htmr::emr::hoi {
// Original GRAB fullpose is absolute 55-joint axis-angle, with subject
// template, expression, zero betas and flat_hand_mean=true. nullopt retains
// source FPS.
SmplxParams read_grab_body(const std::filesystem::path &sequence,
                           const std::filesystem::path &grab_root,
                           std::optional<double> target_fps = 30.);
HumanMotion load_grab_body(const std::filesystem::path &sequence,
                           const std::filesystem::path &grab_root,
                           std::optional<double> target_fps,
                           const std::filesystem::path &model_root);
} // namespace htmr::emr::hoi
