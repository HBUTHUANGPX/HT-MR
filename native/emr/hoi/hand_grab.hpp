#pragma once
#include "hand_input.hpp"
#include "emr/dexterous/hand_pair.hpp"
namespace htmr::emr::hoi {
// Native GRAB/MANO output -> raw hand/contact scenes for the production solver.
// No external surface, anchors, object planes or solved palms. Left is mirrored
// into the canonical right-hand scene; all selected source frames are retained.
std::array<HandPairInput,2> grab_hand_scenes(const GrabHoiInput&);
}
