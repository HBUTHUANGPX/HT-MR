#pragma once
#include "hand_pipeline.hpp"

namespace htmr::emr {
// Rebuilds scoring inputs, not the optimization solve. Returns original
// run_frax/run_keypoints info fields for merging into HandBenchMethod::info.
// Optional object frames must be the same ones consumed by the solve.
// body_names preserves articulated report labels from the dataset adapter.
// The helper never solves and never reconstructs unretained prior durations.
umr::Value hand_bench_diagnostics(
    const HandRobotSpec&, const NativeHumanHandInput&,
    const HandContactSourceInput&, const HandThumbMap&,
    const HandPipelineOptions&, const HandPipelineResult&,
    const std::vector<DexterousHandFrame>& objects = {},
    const std::vector<std::string>& body_names = {});
} // namespace htmr::emr
