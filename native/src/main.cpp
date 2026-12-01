#include "umr/arguments.hpp"
#include "umr/array.hpp"
#include "umr/config.hpp"
#include <iostream>
#include <string_view>
int main(int argc, char **argv) {
  try {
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
                       "retargeting is not implemented yet");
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
