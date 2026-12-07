// Test-only driver: the production CLI has no raw-capture environment switch.
#include "cli.hpp"
#include "dexterous_cli.hpp"
#include "hoi_compare_cli.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
int main(int argc, char **argv) {
  try {
    if (argc < 3 || std::string(argv[1]) != "visualize")
      throw std::invalid_argument("expected visualize locomotion|hoi");
    const char *root = std::getenv("HTMR_VIS_RAW_CAPTURE");
    if (!root)
      throw std::invalid_argument("HTMR_VIS_RAW_CAPTURE is required");
    std::filesystem::create_directories(root);
    size_t n = 0;
    htmr::emr::FrameObserver observer = [&](const htmr::emr::vis::Image &im) {
      std::ofstream out(std::filesystem::path(root) /
                            ("frame-" + std::to_string(n++) + ".ppm"),
                        std::ios::binary);
      out << "P6\n" << im.width << ' ' << im.height << "\n255\n";
      out.write(reinterpret_cast<const char *>(im.pixels.data()),
                im.pixels.size());
      if (!out)
        throw std::runtime_error("failed to capture frame");
    };
    if (std::string(argv[2]) == "locomotion")
      return htmr::emr::locomotion_visualize_main(argc - 2, argv + 2, observer);
    if (std::string(argv[2]) == "hoi")
      return htmr::emr::hoi_visualize_main(argc - 2, argv + 2, observer);
    if (std::string(argv[2]) == "dexterous")
      return htmr::emr::dexterous_visualize_main(argc - 2, argv + 2, false,
                                                 observer);
    if (std::string(argv[2]) == "dexterous-bimanual" ||
        std::string(argv[2]) == "dexterous_bimanual")
      return htmr::emr::dexterous_visualize_main(argc - 2, argv + 2, true,
                                                 observer);
    if (std::string(argv[2]) == "hoi-compare" ||
        std::string(argv[2]) == "hoi_compare")
      return htmr::emr::hoi_compare_visualize_main(argc - 2, argv + 2,
                                                   observer);
    throw std::invalid_argument("unknown visualization");
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
