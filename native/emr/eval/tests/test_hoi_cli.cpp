#include "test_support.hpp"
namespace fs = std::filesystem;
using namespace htmr::emr::eval_test;
int main(int argc, char **argv) try {
  need(argc == 2, "usage: test_hoi_cli emr-native");
  fs::path binary = fs::absolute(argv[1]);
  Temp temp;
  auto root = temp.path;
  J env = {{"EMR_OUTPUTS_DIR", root.string()}};
  auto invoke = [&](std::vector<std::string> args) {
    args.insert(args.begin(), binary.string());
    return run(args, {}, env, root / "cli.log");
  };
  need(invoke({"eval", "hoi", "--help"}) == 0, "help failed");
  auto help = bytes(root / "cli.log");
  need(help.find("--run") != std::string::npos &&
           help.find("--floating-ref") != std::string::npos,
       "public help options");
  auto manifest = root / "clips.json", config = root / "metrics.json";
  write(manifest, J{{"clips", J::array({J{{"dataset", "grab"},
                                          {"sequence", "s1/a"},
                                          {"tags", {"rigid"}}},
                                        J{{"dataset", "grab"},
                                          {"sequence", "s1/b"},
                                          {"tags", {"rigid"}}}})},
                    {"groups", {{"development", {"s1/a"}}}}});
  write(
      config,
      J{{"spec", "test"},
        {"groups",
         J::array({J{
             {"name", "Acceptance"},
             {"rows",
              J::array({J{{"key", "x"}, {"label", "x"}, {"pool", "pooled:n"}},
                        J{{"key", "peak"}, {"label", "peak"}, {"pool", "max"}},
                        J{{"key", "solve_fps"},
                          {"label", "FPS"},
                          {"pool", "fps"}}})}}})},
        {"gates", J::array({J{{"name", "x"},
                              {"label", "x"},
                              {"key", "x"},
                              {"op", ">="},
                              {"value", 10}},
                            J{{"name", "r2"},
                              {"label", "r2"},
                              {"key", "peak"},
                              {"op", "<="},
                              {"value", 3},
                              {"round", 2}}})},
        {"targets", J::array({J{{"key", "x"}, {"op", ">="}, {"value", 10}}})}});
  for (int i = 0; i < 2; ++i) {
    std::string clip = i ? "s1_b" : "s1_a";
    write(root / "run/eval" / (clip + ".json"),
          J{{"clip", clip},
            {"x", i ? 30 : 10},
            {"n", i ? 3 : 1},
            {"peak", i ? 4 : 2},
            {"solve_s", i ? 3 : 1},
            {"frames", i ? 6 : 2},
            {"pass", 100.},
            {"pass_r2", i ? 0. : 100.},
            {"gates", {{"x", true}, {"r2", !i}}}});
  }
  auto before = hashes(root / "run/eval");
  std::vector<std::string> args = {
      "eval",     "hoi",           "--run",
      "emr=run",  "--clips",       manifest.string(),
      "--out",    "tables/result", "--groups",
      "--by-tag", "--metrics",     config.string()};
  const int result = invoke(args);
  need(result == 0, bytes(root / "cli.log"));
  auto out = read(root / "tables/result.json");
  std::vector<std::string> keys;
  for (auto i = out.at("summary").begin(); i != out.at("summary").end(); ++i)
    keys.push_back(i.key());
  need(keys == std::vector<std::string>{"all", "development", "tag:rigid"},
       "summary group ordering");
  auto a = out["summary"]["all"]["emr"];
  need(a["x"] == 25 && a["peak@worst"] == 4 && a["solve_fps"] == 2,
       "weighted/max/fps pooling");
  need(a["pass_count"] == 2 && a["pass_r2_count"] == 1 &&
           a["gate_pass"]["r2"] == 50,
       "gate counts");
  need(out["summary"]["development"]["emr"]["x"] == 10, "development subset");
  for (auto &v : out["runs"])
    need(!fs::path(v.get<std::string>()).is_absolute(), "relative run paths");
  auto md = bytes(root / "tables/result.md");
  auto first = md.find("### Per clip");
  need(first != std::string::npos &&
           md.find("### Per clip", first + 1) == std::string::npos,
       "one per-clip section");
  need(exact(before, hashes(root / "run/eval")), "cache rewritten");
  need(invoke({"eval", "hoi", "--run=emr=run", "--clips=" + manifest.string(),
               "--out=tables/equals", "--metrics=" + config.string(),
               "--groups", "--by-tag"}) == 0,
       "equals syntax");
  need(exact(read(root / "tables/equals.json"), out), "equals output");
  cpu_set_t cpus;
  CPU_ZERO(&cpus);
  need(sched_getaffinity(0, sizeof cpus, &cpus) == 0, "CPU affinity");
  std::vector<int> cores;
  for (int i = 0; i < CPU_SETSIZE && cores.size() < 2; ++i)
    if (CPU_ISSET(i, &cpus))
      cores.push_back(i);
  if (cores.size() == 2) {
    auto workers = args;
    workers.insert(workers.end(), {"--cores", std::to_string(cores[0]) + "," +
                                                  std::to_string(cores[1])});
    need(invoke(workers) == 0, "workers failed");
    need(exact(read(root / "tables/result.json"), out),
         "worker report differs");
    need(exact(before, hashes(root / "run/eval")), "worker cache rewritten");
  }
  for (auto invalid : std::vector<std::vector<std::string>>{
           {},
           {"--run", "emr=run", "--clips"},
           {"--run", "emr=run", "--unknown"}}) {
    invalid.insert(invalid.begin(), {"eval", "hoi"});
    need(invoke(invalid) != 0, "invalid CLI accepted");
  }
  std::cout << "HOI help/cache/group/tag/weighted pooling contract passed\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
