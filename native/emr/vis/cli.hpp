#pragma once
#include "render.hpp"
#include <functional>
namespace htmr::emr {
// Optional observer exposes unencoded frames to native embedding and oracle
// tests.
using FrameObserver = std::function<void(const vis::Image &)>;
int locomotion_visualize_main(int argc, char **argv,
                              const FrameObserver &observer = {});
int hoi_visualize_main(int argc, char **argv,
                       const FrameObserver &observer = {});
// Observer order: video frames, individual sheet panels, then stills. Sheet
// panels use sheet-scale dimensions; the final stacked sheet is not observed.
// Observers are process-local and are not transferred to exec workers.
int hoi_compare_visualize_main(int argc, char **argv,
                               FrameObserver observer = {});
} // namespace htmr::emr
