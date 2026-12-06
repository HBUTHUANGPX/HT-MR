#include "cli.hpp"
#include <algorithm>
#include <exception>
#include <iostream>
#include <string>
namespace htmr::emr::data {
int data_main(int argc, char **argv) {
  if (argc > 0 &&
      (std::string(argv[0]) == "dexterous" || std::string(argv[0]) == "hoi" ||
       std::string(argv[0]) == "locomotion")) {
    --argc;
    ++argv;
  }
  if (!argc || std::string(argv[0]) == "--help" ||
      std::string(argv[0]) == "-h") {
    std::cout
        << "emr-native data [dexterous|hoi|locomotion] COMMAND [options]\n"
           "  oakink2-manifest  humoto-to-smplx  humoto-object-parts\n"
           "  bones-seed-splits  noisy-inputs  lafan1-to-smplx\n"
           "  100style-to-smplx  bones-seed-to-smplx\n  bones-seed-to-soma  100style-to-soma  lafan1-to-soma\n";
    return argc ? 0 : 2;
  }
  std::string command = argv[0];
  std::replace(command.begin(), command.end(), '_', '-');
  try {
    if (command == "bones-seed-to-soma") return bones_soma_main(argc, argv);
    if (command == "100style-to-soma") return style_soma_main(argc, argv);
    if (command == "lafan1-to-soma") return lafan_soma_main(argc, argv);
    if (command == "oakink2-manifest")
      return manifest_main(argc, argv);
    if (command == "bones-seed-splits")
      return splits_main(argc, argv);
    if (command == "noisy-inputs")
      return noisy_main(argc, argv);
    if (command == "humoto-to-smplx")
      return humoto_to_smplx_main(argc, argv);
    if (command == "humoto-object-parts")
      return humoto_object_parts_main(argc, argv);
    if (command == "100style-to-smplx")
      return style_main(argc, argv);
    if (command == "bones-seed-to-smplx")
      return bones_main(argc, argv);
    if (command == "lafan1-to-smplx")
      return lafan_main(argc, argv);
    std::cerr << "emr-native data: unknown command: " << command << '\n';
    return 2;
  } catch (const std::exception &error) {
    std::cerr << "emr-native data " << command << ": " << error.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
