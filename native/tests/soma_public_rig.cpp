#include "umr/soma_rig.hpp"
#include "umr/value.hpp"
#include "umr/test_thread_profile.hpp"
#include <fstream>
#include <iostream>
int main(int argc, char **argv) {
  if (argc != 4)
    return 2;
  umr::test::require_ambient16(__FILE__);
  try {
    auto raw = umr::load_cache(argv[1]);
    std::ifstream f(argv[2]);
    std::string s{std::istreambuf_iterator<char>(f), {}};
    auto v = umr::parse_json(s);
    std::vector<std::string> names;
    for (auto &n : v.items)
      names.push_back(n.text);
    umr::save_cache(argv[3], umr::soma_public_rig(raw, names));
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
