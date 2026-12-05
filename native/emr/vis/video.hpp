#pragma once
#include "render.hpp"
#include <filesystem>
#include <functional>
#include <memory>

namespace htmr::emr::vis {
// Images are packed RGB24. MP4 repeats the last row/column to reach even size;
// PNG and GIF preserve the input dimensions. No whole-video frame cache is
// used.
Image pad_to_even(const Image &image);
// Concatenate compatible streams without re-encoding; retain the .txt manifest.
void concat_mp4(const std::filesystem::path &out,
                const std::vector<std::filesystem::path> &paths);

class VideoWriter {
public:
  // quality follows imageio_ffmpeg's supported [1,10] range (8 => CRF 10).
  explicit VideoWriter(const std::filesystem::path &path, double fps = 30.,
                       double quality = 8.);
  ~VideoWriter();
  VideoWriter(const VideoWriter &) = delete;
  VideoWriter &operator=(const VideoWriter &) = delete;
  void append(const Image &image);
  // Explicit close reports encoder errors. Repeated successful close is
  // harmless. Closing before the first frame throws; the destructor never
  // throws.
  void close();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Return true after filling the next frame, false at end. The writer retains at
// most one frame; a callback can reuse its Image allocation across invocations.
using FrameSource = std::function<bool(Image &)>;
std::filesystem::path write_mp4(const std::filesystem::path &path,
                                const FrameSource &next, double fps = 30.,
                                double quality = 8.);
std::filesystem::path write_mp4(const std::filesystem::path &path,
                                const std::vector<Image> &frames,
                                double fps = 30., double quality = 8.);
std::filesystem::path write_png(const std::filesystem::path &path,
                                const Image &image);
std::filesystem::path write_gif(const std::filesystem::path &path,
                                const FrameSource &next, double fps = 15.,
                                int loop = 0);
std::filesystem::path write_gif(const std::filesystem::path &path,
                                const std::vector<Image> &frames,
                                double fps = 15., int loop = 0);
} // namespace htmr::emr::vis
