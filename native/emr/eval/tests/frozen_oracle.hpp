#pragma once
#include "parity_runner.hpp"
namespace htmr::emr::eval_test {
// Oracle generation is a byte-preserving export of independently generated,
// SHA256-sealed original-EMR data, never a native evaluator invocation.
inline int export_oracle(int argc, char **argv, const std::string &kind) {
  try {
    std::filesystem::path source, out, ref;
    std::string sequence;
    std::map<std::string, std::string> options;
    std::vector<std::string> robots;
    for (int i = 1; i < argc; ++i) {
      std::string key = argv[i];
      need(i + 1 < argc, "missing option value");
      std::string value = argv[++i];
      if (key == "--frozen-root")
        source = value;
      else if (key == "--out" || key == "--output")
        out = value;
      else if (key == "--reference-root")
        ref = std::filesystem::absolute(value);
      else if (key == "--robot")
        robots.push_back(value);
      else if (key == "--sequence")
        sequence = value;
      else if (key == "--converted-root" || key == "--body-models" ||
               key == "--mano-models" || key == "--config-root" ||
               key == "--assets-root")
        options[key] = value;
      else
        throw std::runtime_error("unknown option: " + key);
    }
    need(!source.empty(), "--frozen-root required");
    need(!out.empty(), "--out/--output required");
    auto manifest = read(source / "frozen-manifest.json");
    validate_manifest(source, manifest);
    if (!ref.empty())
      need(ref == std::filesystem::path(manifest.at("reference_root").get<std::string>()),
           "reference root differs from frozen provenance");
    if (kind == "robot") {
      need(robots.empty() || options.count("--assets-root"),
           "--robot requires --assets-root");
      std::set<std::string> selected = {
          "mixed",     "visual",        "auto", "collision",
          "tree_zero", "zero_contacts", "urdf"};
      for (auto &r : robots)
        selected.insert(std::filesystem::path(r).stem().string());
      for (auto &name : selected) {
        auto p = sealed_candidate(source, manifest, name + ".oracle.json");
        need(std::filesystem::exists(p), "no independent frozen oracle for robot " + name);
        auto j = read(p);
        need(j.at("schema") == 1 && j.at("q").size() == 30,
             "robot oracle schema/frames");
        if (j.at("config_root") != "synthetic") {
          for (auto [key, field] :
               std::vector<std::pair<std::string, std::string>>{
                   {"--config-root", "config_root"},
                   {"--assets-root", "assets_root"}})
            if (options.count(key))
              need(std::filesystem::absolute(options.at(key)) ==
                       std::filesystem::path(j.at(field).get<std::string>()),
                   "frozen robot root mismatch");
        }
        htmr::emr::eval_test::copy(p, out / p.filename());
      }
      // Never recursively copy an unvalidated directory: every asset is sealed.
      for (const auto &relative : files(source / "synthetic")) {
        const auto candidate = std::filesystem::path("synthetic") / relative;
        htmr::emr::eval_test::copy(sealed_candidate(source, manifest, candidate),
                        out / candidate);
      }
      J exported = read(sealed_candidate(source, manifest, "manifest.json"));
      J list = J::array();
      for (auto &name : selected) {
        auto p = out / (name + ".oracle.json");
        list.push_back(J{{"path", p.filename().string()}, {"sha256", sha(p)}});
      }
      exported["oracles"] = list;
      write(out / "manifest.json", exported);
    } else if (kind == "geometry") {
      auto p = sealed_candidate(source, manifest, "oracle.json");
      auto j = read(p);
      need(j.at("schema") == 1 && j.at("hulls").size() == 3 &&
               j.at("sdfs").size() == 3,
           "geometry coverage");
      if (!ref.empty())
        need(sha(ref / "extreme_motion_retargeting/eval/hoi.py") ==
                 j.at("reference_sha256").get<std::string>(),
             "geometry reference source changed");
      htmr::emr::eval_test::copy(p, out);
    } else {
      need(!sequence.empty(), "--sequence required");
      std::filesystem::path found;
      for (auto &name : files(source)) {
        if (std::filesystem::path(name).extension() != ".json" ||
            name == "frozen-manifest.json")
          continue;
        auto candidate = sealed_candidate(source, manifest, name);
        auto j = read(candidate);
        if (j.value("sequence", std::string{}) != sequence)
          continue;
        bool match = true;
        for (auto [key, field] :
             std::vector<std::pair<std::string, std::string>>{
                 {"--converted-root", "converted_root"},
                 {"--body-models", "body_models"},
                 {"--mano-models", "mano_models"}}) {
          need(options.count(key), key + " required");
          match &= std::filesystem::absolute(options.at(key)) ==
                   std::filesystem::path(j.at(field).get<std::string>());
        }
        if (!match)
          continue;
        need(j.at("schema") == 1, "HUMOTO schema");
        std::set<std::string> cases;
        for (auto &c : j.at("cases"))
          cases.insert(c.at("name").get<std::string>());
        need(cases.count("contact") && cases.count("limited"),
             "HUMOTO contact/limited coverage");
        if (j.at("cases")[0].at("source_frames").size() >= 2)
          need(cases.count("window"), "HUMOTO window coverage");
        need(found.empty(), "ambiguous frozen HUMOTO oracle");
        found = candidate;
      }
      need(!found.empty(), "no frozen independent HUMOTO oracle matches "
                           "requested input; generate new reference offline");
      htmr::emr::eval_test::copy(
          sealed_candidate(source, manifest, found.lexically_relative(source)),
          out);
    }
    std::cout << "Exported SHA256-verified original " << kind << " oracle to "
              << out << '\n';
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
// Exercise the real exporter in-process; no subprocess or evaluator is used.
inline void frozen_export_self_test() {
  Temp temp;
  const auto source = temp.path / "frozen", output = temp.path / "export.json";
  const auto converted = temp.path / "converted", body = temp.path / "body",
             mano = temp.path / "mano";
  put(source / "sealed.txt", "independent reference evidence");
  J manifest = {{"origin", "independent-original-emr"},
                {"files", {{"sealed.txt", sha(source / "sealed.txt")}}}};
  J oracle = {
      {"schema", 1},
      {"sequence", "matching"},
      {"converted_root", converted.string()},
      {"body_models", body.string()},
      {"mano_models", mano.string()},
      {"cases", J::array({J{{"name", "contact"}, {"source_frames", {0}}},
                          J{{"name", "limited"}}})}};
  write(source / "matching.json", oracle);
  write(source / "frozen-manifest.json", manifest);
  // The old whole-manifest check passes, but the matching JSON is unsealed.
  validate_manifest(source, manifest);
  rejects([&] { sealed_candidate(source, manifest, "matching.json"); });
  std::vector<std::string> args = {
      "export-test",      "--frozen-root", source.string(), "--out",
      output.string(),    "--sequence",    "matching",      "--converted-root",
      converted.string(), "--body-models", body.string(),   "--mano-models",
      mano.string()};
  std::vector<char *> argv;
  for (auto &arg : args)
    argv.push_back(arg.data());
  auto invoke = [&] {
    return export_oracle(int(argv.size()), argv.data(), "humoto");
  };
  need(invoke() != 0 && !std::filesystem::exists(output),
       "unsealed matching HUMOTO JSON was exported");
  // Seal the exact same candidate: it must now succeed byte-for-byte.
  manifest["files"]["matching.json"] = sha(source / "matching.json");
  write(source / "frozen-manifest.json", manifest);
  need(invoke() == 0 && bytes(output) == bytes(source / "matching.json"),
       "sealed matching HUMOTO JSON did not export");
  std::filesystem::remove(output);
  put(source / "matching.json", bytes(source / "matching.json") + " ");
  rejects([&] { sealed_candidate(source, manifest, "matching.json"); });
  need(invoke() != 0 && !std::filesystem::exists(output),
       "tampered sealed JSON was exported");
  // Fixed-name geometry/robot candidates and recursive robot assets use the
  // same membership check, even when their bytes equal a sealed file.
  for (const auto &relative : {"oracle.json", "mixed.oracle.json",
                               "manifest.json", "synthetic/extra.xml"}) {
    put(source / relative, bytes(source / "sealed.txt"));
    rejects([&] { sealed_candidate(source, manifest, relative); });
  }
  std::cout << "Frozen export membership/hash mutation checks passed\n";
}
} // namespace eval_test
