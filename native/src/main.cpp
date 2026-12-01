#include "umr/arguments.hpp"
#include "umr/array.hpp"
#include "umr/config.hpp"
#include <iostream>
#ifdef UMR_TRAINING_WORKFLOW
#include "umr/correspondence_dataset.hpp"
#include "umr/training_workflow.hpp"
#endif
#ifdef UMR_RETARGET_WORKFLOW
#include "umr/retarget.hpp"
#endif
#ifdef UMR_SOURCE_WORKFLOW
#include "umr/source_setup.hpp"
#endif
#include <string_view>
namespace {
umr::Value workflow_arguments(const std::vector<std::string> &cli,
                              const std::filesystem::path &root) {
  std::vector<std::string> rest;
  umr::Value extra = umr::Value::object();
  for (size_t i = 0; i < cli.size(); ++i) {
    if (cli[i] == "--local-region-prepared" ||
        cli[i] == "--local-region-audit-dir" ||
        cli[i] == "--trajectory-trace") {
      auto key = cli[i] == "--trajectory-trace" ? "trajectory_trace"
                 : cli[i] == "--local-region-prepared"
                     ? "local_region_prepared"
                     : "local_region_audit_dir";
      if (++i == cli.size())
        throw umr::Error("ArgumentError", "Missing local region path");
      extra.set(key,
                umr::Value::string(std::filesystem::absolute(cli[i]).string()));
    } else
      rest.push_back(cli[i]);
  }
  if (auto *prepared = extra.find("local_region_prepared")) {
    rest.push_back("--slots");
    rest.push_back(
        (std::filesystem::path(prepared->text) / "constrained_slots.npz")
            .string());
  }
  auto args = umr::parse_retarget_arguments(rest, root);
  for (auto &[key, value] : extra.entries)
    args.set(key, value);
  if (auto *directory = extra.find("local_region_audit_dir")) {
    if (!extra.find("local_region_prepared"))
      throw umr::Error("ArgumentError",
                       "Local region audit requires prepared regions");
    if (!std::filesystem::create_directories(directory->text))
      throw umr::Error("FileExistsError", "Audit directory already exists");
  }
  return args;
}
} // namespace
int main(int argc, char **argv) {
  try {
#ifdef UMR_TRAINING_WORKFLOW
    if (argc == 8 && std::string_view(argv[1]) == "build-correspondence" &&
        std::string_view(argv[2]) == "--root" &&
        std::string_view(argv[4]) == "--config" &&
        std::string_view(argv[6]) == "--out") {
      auto config = umr::load_config(argv[5], argv[3]);
      umr::build_correspondence_dataset(config, argv[3], argv[7]);
      return 0;
    }
    if (argc >= 2 && std::string_view(argv[1]) == "train-correspondence") {
      std::vector<std::string> args;
      for (int i = 2; i < argc; ++i)
        args.emplace_back(argv[i]);
      umr::train_correspondence(umr::parse_training_arguments(args));
      return 0;
    }
#endif
    if (argc >= 2 && std::string_view(argv[1]) == "inspect-training-args") {
      std::vector<std::string> args;
      for (int i = 2; i < argc; ++i)
        args.emplace_back(argv[i]);
      std::cout << umr::parse_training_arguments(args).json() << '\n';
      return 0;
    }
#ifdef UMR_SOURCE_WORKFLOW
    if (argc >= 5 && std::string_view(argv[1]) == "prepare-source-cache" &&
        std::string_view(argv[2]) == "--root") {
      std::vector<std::string> cli;
      for (int i = 4; i < argc; ++i)
        cli.emplace_back(argv[i]);
      auto args = workflow_arguments(cli, argv[3]);
      auto *destination = args.find("source_feature_cache");
      if (!destination || destination->kind == umr::Value::Kind::Null)
        throw umr::Error("ValueError", "--source-feature-cache is required");
      auto setup = umr::prepare_smpl_source(args, argv[3]);
      umr::BodyRuntime runtime;
      umr::build_smpl_source_features(
          destination->text, runtime, args.find("smplx_model_dir")->text,
          setup.motion, setup.frames, setup.reference, setup.faces,
          setup.binding, setup.parts, setup.selected, setup.options);
      return 0;
    }
#endif
#ifdef UMR_RETARGET_WORKFLOW
    if (argc >= 5 && std::string_view(argv[1]) == "retarget" &&
        std::string_view(argv[2]) == "--root") {
      std::vector<std::string> cli;
      for (int i = 4; i < argc; ++i)
        cli.emplace_back(argv[i]);
      auto args = workflow_arguments(cli, argv[3]);
      umr::retarget_smpl_cached(args, argv[3]);
      return 0;
    }
#endif
    if (argc >= 5 && std::string_view(argv[1]) == "inspect-args" &&
        std::string_view(argv[2]) == "--root") {
      std::vector<std::string> args;
      for (int i = 4; i < argc; ++i)
        args.emplace_back(argv[i]);
      std::cout << umr::parse_retarget_arguments(args, argv[3]).json() << '\n';
      return 0;
    }
    if (argc == 4 && std::string_view(argv[1]) == "copy-cache") {
      auto arrays = umr::load_cache(argv[2]);
      umr::save_cache(argv[3], arrays);
      std::cout << "{\"status\":\"ok\"}\n";
      return 0;
    }
    if (argc != 5 || std::string_view(argv[1]) != "inspect-config" ||
        std::string_view(argv[2]) != "--root")
      throw umr::Error("ValueError",
                       "Usage: umr-native inspect-config --root ROOT CONFIG; "
                       "prepare-source-cache --root ROOT --config CONFIG; "
                       "retarget --root ROOT --config CONFIG");
    std::cout << umr::load_config(argv[4], argv[3]).json() << '\n';
    return 0;
  } catch (const umr::Error &e) {
    auto out = umr::Value::object();
    out.set("error", umr::Value::string(e.category));
    out.set("message", umr::Value::string(e.what()));
    std::cerr << out.json() << '\n';
    return 1;
  } catch (const std::exception &e) {
    auto out = umr::Value::object();
    out.set("error", umr::Value::string("RuntimeError"));
    out.set("message", umr::Value::string(e.what()));
    std::cerr << out.json() << '\n';
    return 1;
  }
}
