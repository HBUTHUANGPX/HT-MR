#include "reference_comparison.hpp"
#include "robot_composition.hpp"
#include <boost/property_tree/xml_parser.hpp>
#include <fstream>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <sstream>
#include <unistd.h>
using namespace htmr::emr::hoi;
using Tree = boost::property_tree::ptree;
using Fields = std::map<std::string, std::string>;
void flatten(const Tree &t, const std::string &path, Fields &out) {
  if (auto a = t.get_child_optional("<xmlattr>"))
    for (auto &[k, v] : *a)
      out[path + "/@" + k] = v.data();
  std::map<std::string, int> indices;
  for (auto &[k, v] : t)
    if (k != "<xmlattr>" && k != "<xmlcomment>") {
      auto suffix = k + "[" + std::to_string(indices[k]++) + "]";
      flatten(v, path + "/" + suffix, out);
    }
}
std::optional<std::vector<double>> numbers(const std::string &s) {
  std::istringstream in(s);
  std::vector<double> v;
  double d;
  while (in >> d)
    v.push_back(d);
  if (!in.eof() || v.empty())
    return {};
  return v;
}
int main(int argc, char **argv) {
  try {
    if (argc < 3)
      throw std::runtime_error("usage: oracle-root config-root [--exact]");
    bool exact = argc > 3 && std::string(argv[3]) == "--exact";
    std::filesystem::path root = argv[1], configs = argv[2];
    auto actual =
        compose_hoi_robot(configs / "robots/unitree_g1_sharpa_wave.json",
                          configs, root / "assets");
    Tree a, e;
    std::istringstream text(actual.urdf);
    read_xml(text, a);
    read_xml((root / "expected.urdf").string(), e);
    Fields af, ef;
    flatten(a, "", af);
    flatten(e, "", ef);
    if (af.size() != ef.size())
      throw std::runtime_error("XML field count");
    test::Comparison comparison;
    bool formula = true;
    for (auto &[k, expected] : ef) {
      auto it = af.find(k);
      if (it == af.end())
        throw std::runtime_error("missing XML field " + k);
      auto av = numbers(it->second), ev = numbers(expected);
      if (av && ev) {
        if (av->size() != ev->size())
          throw std::runtime_error("XML numeric shape " + k);
        for (size_t i = 0; i < av->size(); ++i) {
          auto before = comparison.differing_values;
          comparison.observe((*av)[i], (*ev)[i]);
          double error = std::abs((*av)[i] - (*ev)[i]);
          formula &= error <= 2e-11;
          if (comparison.differing_values > before)
            std::cout << k << " actual=" << std::setprecision(17) << (*av)[i]
                      << " expected=" << (*ev)[i] << '\n';
        }
      } else if (it->second != expected)
        throw std::runtime_error("XML semantic mismatch " + k);
    }
    nlohmann::ordered_json ec;
    std::ifstream(root / "expected.json") >> ec;
    auto ac = nlohmann::ordered_json::parse(actual.humanoid.json());
    ec.erase("urdf");
    ac.erase("urdf");
    ec["evaluation"].erase("hoi_config");
    ac["evaluation"].erase("hoi_config");
    if (ac != ec)
      throw std::runtime_error("expanded robot config mismatch");
    if (actual.hand_joints[0].size() != 22 ||
        actual.hand_joints[1].size() != 22)
      throw std::runtime_error("combined hand joint count");
    auto cache = root / ("native-cache-test-" + std::to_string(getpid()));
    auto files = write_hoi_robot_cache(actual, cache);
    if (!std::filesystem::is_regular_file(files.urdf) ||
        !std::filesystem::is_regular_file(files.config))
      throw std::runtime_error("native cache missing");
    std::filesystem::remove_all(cache);
    std::cout << "robot composition values=" << comparison.compared
              << " different_values=" << comparison.differing_values
              << " different_bytes=" << comparison.differing_bytes
              << " max_abs=" << comparison.max_abs << '\n';
    return (exact ? comparison.differing_bytes || comparison.nonfinite
                  : !formula)
               ? 1
               : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
