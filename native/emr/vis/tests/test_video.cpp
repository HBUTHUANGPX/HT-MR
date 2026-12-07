#include "video.hpp"
#include <cerrno>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <sys/wait.h>

using namespace htmr::emr::vis;
namespace fs = std::filesystem;
void require(bool ok, const char *why) {
  if (!ok)
    throw std::runtime_error(why);
}
template <class F> void rejects(F f) {
  bool threw = false;
  try {
    f();
  } catch (const std::exception &) {
    threw = true;
  }
  require(threw, "expected encoder error");
}
Image solid(int w, int h, uint8_t r, uint8_t g, uint8_t b) {
  Image im{w, h, std::vector<uint8_t>(size_t(w) * h * 3)};
  for (size_t i = 0; i < im.pixels.size(); i += 3) {
    im.pixels[i] = r;
    im.pixels[i + 1] = g;
    im.pixels[i + 2] = b;
  }
  return im;
}
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::invalid_argument("test_video OUTPUT_DIRECTORY");
    fs::path dir = argv[1];
    fs::create_directories(dir);
    // Removing edge replication (or padding even images) breaks these literals.
    Image small{1, 3, {1, 2, 3, 4, 5, 6, 7, 8, 9}};
    auto padded = pad_to_even(small);
    require(padded.width == 2 && padded.height == 4, "odd dimensions");
    require(padded.pixels == std::vector<uint8_t>{1, 2, 3, 1, 2, 3, 4, 5,
                                                  6, 4, 5, 6, 7, 8, 9, 7,
                                                  8, 9, 7, 8, 9, 7, 8, 9},
            "replicated edges");
    auto even = pad_to_even(padded);
    require(even.width == 2 && even.height == 4 && even.pixels == padded.pixels,
            "even unchanged");
    rejects([] { pad_to_even(Image{}); });
    rejects([] { pad_to_even(Image{1, 1, {0}}); });
    rejects([&] { VideoWriter w(dir / "bad.mp4", 0); });
    rejects([&] {
      VideoWriter w(dir / "bad.mp4", std::numeric_limits<double>::infinity());
    });
    rejects([&] { VideoWriter w(dir / "bad.mp4", 30, 11); });
    rejects([&] { VideoWriter w(dir / "bad.mp4", 30, 0); });
    rejects([&] {
      VideoWriter w(dir / "empty.mp4");
      w.close();
    });
    rejects([&] { write_gif(dir / "empty.gif", std::vector<Image>{}); });
    auto red = solid(17, 15, 255, 0, 0);
    auto green = solid(17, 15, 0, 255, 0);
    auto blue = solid(17, 15, 0, 0, 255);
    {
      VideoWriter writer(dir / "odd ; literal.mp4", 12.5);
      writer.append(red);
      // This size pads to the same dimensions, but original input sizes must
      // match.
      rejects([&] { writer.append(solid(18, 16, 255, 0, 0)); });
      writer.append(green);
      writer.append(blue);
      writer.close();
      writer.close();
      rejects([&] { writer.append(red); });
    }
    fs::copy_file(dir / "odd ; literal.mp4", dir / "quote ' clip.mp4");
    concat_mp4(dir / "joined.mp4", {dir / "odd ; literal.mp4", dir / "quote ' clip.mp4"});
    rejects([&] { concat_mp4(dir / "missing.mp4", {dir / "missing input.mp4"}); });
    // Exception/destruction must still finish and reap an existing encoder.
    {
      VideoWriter writer(dir / "destructor.mp4");
      writer.append(red);
    }
    write_png(dir / "odd.png", red);
    Image pattern = red;
    for (int y = 0; y < 15; ++y)
      for (int x = 0; x < 17; ++x) {
        size_t k = (size_t(y) * 17 + x) * 3;
        pattern.pixels[k] = uint8_t(x * 13);
        pattern.pixels[k + 1] = uint8_t(y * 17);
        pattern.pixels[k + 2] = uint8_t(x + y);
      }
    write_png(dir / "pattern.png", pattern);
    size_t index = 0;
    write_gif(
        dir / "odd.gif",
        [&](Image &image) {
          if (index == 3)
            return false;
          image = index == 0 ? red : index == 1 ? green : blue;
          ++index;
          return true;
        },
        12.5, 2);
    require(index == 3, "GIF callback consumption");
    // An unwritable output must report ffmpeg's nonzero exit, never SIGPIPE.
    fs::create_directories(dir / "is_directory.mp4");
    rejects([&] {
      VideoWriter writer(dir / "is_directory.mp4");
      for (int i = 0; i < 4; ++i)
        writer.append(solid(513, 511, 255, 0, 0));
      writer.close();
    });
    int status = 0;
    require(waitpid(-1, &status, WNOHANG) == -1 && errno == ECHILD,
            "encoder child not reaped");
    std::cout << "Native video fixtures and lifecycle checks passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
