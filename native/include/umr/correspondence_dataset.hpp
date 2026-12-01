#pragma once
#include "umr/config.hpp"
namespace umr {
void build_correspondence_dataset(const Value &config,
                                  const std::filesystem::path &root,
                                  const std::filesystem::path &output);
}
