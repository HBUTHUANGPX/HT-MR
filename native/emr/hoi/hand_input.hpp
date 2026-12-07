#pragma once
#include "emr/dexterous/hand_labels.hpp"
#include "grab_input.hpp"
namespace htmr::emr::hoi {
// Raw dataset -> native human hand surfaces/keypoints/fixed flat-rest bindings.
// Both hands remain in original world coordinates. Robot solves and physical
// contact extraction follow through the dexterous pipeline, not this adapter.
std::array<NativeHumanHandInput, 2> grab_hand_inputs(const GrabHoiInput &);
} // namespace htmr::emr::hoi
