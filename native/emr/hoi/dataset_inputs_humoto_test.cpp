#include "dataset_inputs_humoto.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("HUMOTO raw fixture required");
    nlohmann::json j;
    std::ifstream(argv[1]) >> j;
    auto out = read_humoto_raw(j["root"].get<std::string>(),
                               j["name"].get<std::string>(), j["fps"]);
    size_t count = 0, bad = 0;
    if (out.objects.size() != 2 || out.objects[0].parent ||
        out.objects[1].parent != std::optional<size_t>(0))
      throw std::runtime_error("lost articulated object ancestry");
    auto check = [&](double a, double b, const std::string &label) {
      ++count;
      if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
        if (bad++ < 8)
          std::cerr << label << " " << std::hexfloat << a << " != " << b
                    << '\n';
      }
    };
    if (out.joint_names != j["joint_names"].get<std::vector<std::string>>() ||
        out.times.size() != j["times"].size() ||
        out.objects.size() != j["objects"].size())
      throw std::runtime_error("HUMOTO raw shape/names");
    for (size_t t = 0; t < out.times.size(); ++t) {
      check(out.times[t], j["times"][t], "time");
      for (size_t k = 0; k < out.joint_names.size(); ++k)
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c)
            check(out.joint_global[t][k](r, c), j["joint_global"][t][k][r][c],
                  "joint");
    }
    for (size_t k = 0; k < out.joint_bind.size(); ++k)
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          check(out.joint_bind[k](r, c), j["joint_bind"][k][r][c], "bind");
    for (size_t i = 0; i < out.objects.size(); ++i) {
      const auto &o = out.objects[i];
      auto ref = j["objects"][i];
      if (o.name != ref["name"].get<std::string>() ||
          o.mesh.vertices.size() != ref["vertices"].size() ||
          o.mesh.faces.size() != ref["faces"].size())
        throw std::runtime_error("object identity");
      for (size_t v = 0; v < o.mesh.vertices.size(); ++v)
        for (int d = 0; d < 3; ++d)
          check(o.mesh.vertices[v][d], ref["vertices"][v][d], "vertices");
      for (size_t f = 0; f < o.mesh.faces.size(); ++f)
        for (int d = 0; d < 3; ++d)
          if (o.mesh.faces[f][d] != ref["faces"][f][d].get<int>())
            throw std::runtime_error("faces");
      for (size_t t = 0; t < out.times.size(); ++t)
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c)
            check(o.poses[t](r, c), ref["poses"][t][r][c], "object pose");
    }
    std::cout << count << " scalars, " << bad << " mismatches\n";
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
