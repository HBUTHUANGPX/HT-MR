#pragma once
#include "hand_sequence.hpp"
namespace htmr::emr {
struct HandWindowOptions {
 double translation_tolerance=1e-4,rotation_tolerance=1e-3,joint_tolerance=1e-2;
 int settle=4,max_tail=32,blend=8,step=16;
};
struct HandWindowResult {
 std::vector<DexterousHandFrameResult> frames;
 size_t frames_solved=0,segments=0,unsettled=0;
};
HandWindowResult replay_hand_window(const DexterousHandModel&,
 const std::vector<DexterousHandFrameInput>&,
 const std::vector<DexterousHandFrameResult>& base,const std::vector<bool>& window,
 const DexterousHandSequenceOptions&,const HandWindowOptions& = {});
}
