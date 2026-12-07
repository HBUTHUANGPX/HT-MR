#include "umr/process.hpp"
#include <fstream>
#include <iostream>

int main(int argc, char **argv) {
  try {
    if (argc != 2) return 2;
    // Tampered startup resources must be rejected before this marker exists.
    const std::filesystem::path output = argv[1];
    std::ofstream(output / "main-entered") << "entered\n";
    umr::ChildProcess encode({umr::native_ffmpeg().string(), "-v", "error",
        "-f", "lavfi", "-i", "color=c=red:s=16x16:r=1", "-frames:v", "1",
        "-threads", "1", "-c:v", "rawvideo", "-pix_fmt", "rgb24", "-f", "rawvideo",
        "-y", (output / "frame.rgb").string()});
    encode.close_input();
    std::string line;
    while (encode.read_line(line)) std::cerr << line << '\n';
    if (encode.wait() != 0) return 3;
    if (std::filesystem::file_size(output / "frame.rgb") != 16 * 16 * 3) return 4;
    std::cout << "encoded 16x16 RGB frame through verified FFmpeg\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
