#include <filesystem>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include "emr/locomotion/retarget_entry.hpp"
#ifdef HTMR_ENABLE_EMR_DEXTEROUS
#include "emr/dexterous/retarget_entry.hpp"
#endif
#ifdef HTMR_ENABLE_EMR_HOI
#include "emr/hoi/retarget_entry.hpp"
#endif

#ifdef HTMR_ENABLE_EMR_VIS
#include "emr/vis/cli.hpp"
#include "emr/vis/dexterous_cli.hpp"
#include "emr/vis/hoi_compare_cli.hpp"
#endif
#ifdef HTMR_ENABLE_EMR_EVAL
#include "emr/eval/locomotion.hpp"
#include "emr/eval/hoi_cli.hpp"
#include "emr/eval/compare_dexterous.hpp"
#include "emr/eval/certified_geometry.hpp"
#endif
#ifdef HTMR_ENABLE_EMR_DATA
#include "emr/data/cli.hpp"
#endif
#ifdef HTMR_ENABLE_EMR_TRAINING
#include "umr/arguments.hpp"
#include "umr/correspondence_dataset.hpp"
#include "umr/training_workflow.hpp"
#endif
#ifdef HTMR_ENABLE_EMR_SETUP
#include "emr/setup/common.hpp"
#endif
namespace {
void usage(std::ostream& out) {
  out << "emr-native 2.0\n"
      << "Usage: emr-native <group> <command> [options]\n\n"
      << "Groups:\n"
      << "  retarget locomotion   Native SMPL-X/SOMA locomotion retargeting\n"
      << "  retarget dexterous    Native hand retargeting\n"
      << "  retarget hoi          Native hand/object retargeting\n"
      << "  eval ...              Native evaluation commands\n"
      << "  visualize ...         Native CPU visualization commands\n"
      << "  setup ...             Native asset/setup commands\n"
      << "  data ...              Native data conversion commands\n"
      << "\nTool command:\n"
      << "  emr-native tools check-certified-geometry --mode {exact,certified} --out DIR\n"
      << "\nLegacy runners remain available as htmr-emr-retarget, "
      << "htmr-emr-hand-retarget, and htmr-emr-hoi-retarget.\n";
}
} // namespace

int main(int argc, char** argv) {
  if (argc == 1 || (argc == 2 && (std::string(argv[1]) == "--help" || std::string(argv[1]) == "-h"))) {
    usage(std::cout); return argc == 1 ? 2 : 0;
  }
  if (std::string(argv[1]) == "--version") { std::cout << "2.0\n"; return 0; }
  if (argc < 3) { usage(std::cerr); return 2; }
  const std::string group = argv[1], command = argv[2];
#ifdef HTMR_ENABLE_EMR_SETUP
  if (group == "setup")
    return htmr::emr::setup::setup_main(argc - 2, argv + 2);
#endif
#ifdef HTMR_ENABLE_EMR_EVAL
  if (group == "tools" && (command == "check-certified-geometry" || command == "check_certified_geometry")) return htmr::emr::certified_geometry_main(argc-2, argv+2);
  if (group == "eval" && command == "hoi") return htmr::emr::hoi_eval_main(argc-2, argv+2);
  if (group == "eval" && command == "locomotion") return htmr::emr::locomotion_eval_main(argc-2, argv+2);
  if (group == "eval" && (command == "compare-dexterous" || command == "compare_dexterous_runs")) return htmr::emr::compare_dexterous_main(argc-2, argv+2);
#endif
#ifdef HTMR_ENABLE_EMR_VIS
  if (group == "visualize" && command == "locomotion") return htmr::emr::locomotion_visualize_main(argc-2, argv+2);
  if (group == "visualize" && command == "hoi") return htmr::emr::hoi_visualize_main(argc-2, argv+2);
  if (group == "visualize" && command == "dexterous") return htmr::emr::dexterous_visualize_main(argc-2, argv+2);
  if (group == "visualize" && (command == "dexterous-bimanual" || command == "dexterous_bimanual")) return htmr::emr::dexterous_visualize_main(argc-2, argv+2, true);
  if (group == "visualize" && (command == "hoi-compare" || command == "hoi_compare")) return htmr::emr::hoi_compare_visualize_main(argc-2, argv+2);
#endif
#ifdef HTMR_ENABLE_EMR_DATA
  if (group == "data" && command != "build-dataset" && command != "build-correspondence" && command != "train-correspondence")
    return htmr::emr::data::data_main(argc - 2, argv + 2);
#endif
#ifdef HTMR_ENABLE_EMR_TRAINING
  if (group == "data") {
    try {
      if (command == "build-dataset" && argc >= 5 && std::string(argv[3]) == "--root") {
        auto args = umr::parse_dataset_arguments({argv + 5, argv + argc}, argv[4]);
        umr::build_dataset_cli(args, argv[4]);
        return 0;
      }
      if (command == "build-correspondence" && argc == 9 &&
          std::string(argv[3]) == "--root" && std::string(argv[5]) == "--config" &&
          std::string(argv[7]) == "--out") {
        auto config = umr::load_config(argv[6], argv[4]);
        umr::build_correspondence_dataset(config, argv[4], argv[8]);
        return 0;
      }
      if (command == "train-correspondence") {
        umr::train_correspondence(umr::parse_training_arguments({argv + 3, argv + argc}));
        return 0;
      }
      std::cerr << "emr-native data: invalid arguments for " << command << '\n';
      return 2;
    } catch (const umr::Error &e) {
      if (e.category == "HelpRequested") {
        std::cout << e.what();
        return 0;
      }
      auto error = umr::Value::object();
      error.set("error", umr::Value::string(e.category));
      error.set("message", umr::Value::string(e.what()));
      std::cerr << error.json() << '\n';
      return e.category == "ArgumentError" ? 2 : 1;
    } catch (const std::exception &e) {
      auto error = umr::Value::object();
      error.set("error", umr::Value::string("RuntimeError"));
      error.set("message", umr::Value::string(e.what()));
      std::cerr << error.json() << '\n';
      return 1;
    }
  }
#endif
  if (group == "eval" || group == "visualize" || group == "setup" || group == "data") {
    std::cerr << "emr-native: " << group << ' ' << command << " is not a recognized command in this build\n";
    return 2;
  }
  if (group != "retarget") {
    std::cerr << "emr-native: command group '" << group << "' is unknown\n";
    return 2;
  }
  if (command == "locomotion") {
    std::vector<std::string> a{argv[0]};
    for (int i = 3; i < argc; ++i) a.emplace_back(argv[i]);
    std::vector<char*> v; for (auto& x : a) v.push_back(x.data()); v.push_back(nullptr);
    return run_locomotion_retarget(static_cast<int>(a.size()), v.data());
  }
#ifdef HTMR_ENABLE_EMR_HOI
  if (command == "hoi") {
    std::vector<std::string> a{argv[0]};
    for (int i = 3; i < argc; ++i) a.emplace_back(argv[i]);
    std::vector<char*> v; for (auto& x : a) v.push_back(x.data()); v.push_back(nullptr);
    return run_hoi_retarget(static_cast<int>(a.size()), v.data());
  }
#endif
#ifdef HTMR_ENABLE_EMR_DEXTEROUS
  if (command == "dexterous") {
    std::vector<std::string> a{argv[0]};
    for (int i = 3; i < argc; ++i) a.emplace_back(argv[i]);
    std::vector<char*> v; for (auto& x : a) v.push_back(x.data()); v.push_back(nullptr);
    return run_dexterous_retarget(static_cast<int>(a.size()), v.data());
  }
#endif
  std::cerr << "emr-native: unknown retarget command: " << command << '\n'; return 2;
}
