#pragma once
#include "umr/view_data.hpp"
#include <functional>
#include <span>
namespace umr {
using ViewFrameSink = std::function<void(size_t, std::span<const std::byte>)>;
void render_view_frames(const std::filesystem::path &xml, const Array &qpos,
                        const Value &options, const Cache &overlays,
                        const ViewFrameSink &sink);
} // namespace umr
