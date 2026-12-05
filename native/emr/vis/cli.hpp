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
} // namespace htmr::emr
