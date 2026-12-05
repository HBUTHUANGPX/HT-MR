#pragma once
#include "cli.hpp"
namespace htmr::emr {
int dexterous_visualize_main(int argc, char **argv, bool bimanual = false,
                             FrameObserver observer = {});
}
