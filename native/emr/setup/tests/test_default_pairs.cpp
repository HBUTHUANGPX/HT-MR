// Load a real model once, then exercise pair resolution in memory: no fitting.
#include "common.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::setup;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("expected isolated G1 config path");
    Context ctx(argv[1]);
    auto original_path = ctx.model_path();
    ctx.config["evaluation"]["model"] = nullptr;
    if (ctx.model_path() != original_path)
      throw std::runtime_error(
          "null evaluation model must fall back to mjcf/urdf");
    ctx.config["self_collision"] = {
        {"mirror", true},
        {"pairs", Json::array({Json::array({"pelvis", "left_wrist"})})}};
    const std::vector<std::pair<std::string, std::string>> fallback = {
        {"left_wrist", "pelvis"}, {"pelvis", "right_wrist"}};
    auto check = [&](bool ok, const char *message) {
      if (!ok)
        throw std::runtime_error(message);
    };
    ctx.config["default_spheres"] = nullptr;
    check(ctx.default_pairs() == fallback,
          "null default must use mirrored global pairs");
    ctx.config.erase("default_spheres");
    check(ctx.default_pairs() == fallback,
          "missing default must use global pairs");
    ctx.config["default_spheres"] = "none";
    check(ctx.default_pairs() == fallback,
          "none default must use global pairs");
    ctx.config["default_spheres"] = "test";
    ctx.config["collision_spheres"]["test"] = "config:unused.yml";
    check(ctx.default_pairs() == fallback, "string set must use global pairs");
    ctx.config["collision_spheres"]["test"] = {
        {"source", "config:unused.yml"},
        {"self_collision", {{"pairs", Json::array()}}}};
    check(ctx.default_pairs().empty(),
          "explicit empty set pairs must override global pairs");
    std::cout
        << "default_pairs null/missing/none/string/empty controls passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
