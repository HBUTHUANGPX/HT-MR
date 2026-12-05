#include "dataset_inputs_gltf.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("GLB fixture required");
    nlohmann::json j;
    std::ifstream(argv[1]) >> j;
    DatasetGlbScene s(j["raw"].get<std::string>());
    auto times = j["times"].get<std::vector<double>>();
    size_t count = 0, bad = 0;
    std::map<std::string, size_t> badby;
    auto check = [&](double a, double b, const std::string &label) {
      ++count;
      if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
        if (badby[label]++ < 3)
          std::cerr << label << " " << std::hexfloat << a << " != " << b
                    << '\n';
        ++bad;
      }
    };
    if (s.nodes().size() != j["names"].size() ||
        s.key_times() != j["key_times"].get<std::vector<double>>())
      throw std::runtime_error("GLB node/key count");
    for (size_t i = 0; i < s.nodes().size(); ++i)
      if (s.nodes()[i].name != j["names"][i].get<std::string>() ||
          s.nodes()[i].parent != j["parents"][i].get<int>())
        throw std::runtime_error("GLB node identity");
    for (size_t a = 0; a < j["accessors"].size(); ++a) {
      auto v = s.accessor(a);
      if (v.rows() != int(j["accessors"][a].size()))
        throw std::runtime_error("accessor count");
      for (int r = 0; r < v.rows(); ++r)
        for (int c = 0; c < v.cols(); ++c)
          check(v(r, c), j["accessors"][a][r][c], "accessor");
    }
    auto trs = s.local_trs(times);
    auto G = s.global_transforms(times);
    for (size_t t = 0; t < times.size(); ++t)
      for (size_t n = 0; n < s.nodes().size(); ++n) {
        for (int k = 0; k < 3; ++k) {
          check(trs[t][n].translation[k], j["translation"][t][n][k],
                "translation");
          check(trs[t][n].scale[k], j["scale"][t][n][k], "scale");
        }
        for (int k = 0; k < 4; ++k)
          check(trs[t][n].quaternion_xyzw[k], j["quaternion"][t][n][k], "quat");
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c)
            check(G[t][n](r, c), j["globals"][t][n][r][c], "globals");
      }
    auto m = s.mesh(0);
    auto skin = s.skin();
    for (size_t i = 0; i < m.mesh.vertices.size(); ++i) {
      for (int k = 0; k < 3; ++k)
        check(m.mesh.vertices[i][k], j["mesh"]["vertices"][i][k], "vertices");
      for (int k = 0; k < 4; ++k) {
        check(m.weights(i, k), j["mesh"]["weights"][i][k], "weights");
        if (m.joints(i, k) != j["mesh"]["joints"][i][k])
          throw std::runtime_error("skin joint");
      }
    }
    for (size_t i = 0; i < m.mesh.faces.size(); ++i)
      for (int k = 0; k < 3; ++k)
        if (m.mesh.faces[i][k] != j["mesh"]["faces"][i][k])
          throw std::runtime_error("mesh faces");
    for (size_t i = 0; i < skin.joints.size(); ++i) {
      if (skin.joints[i] != j["skin"]["joints"][i])
        throw std::runtime_error("skin joint node");
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          check(skin.inverse_bind[i](r, c), j["skin"]["inverse_bind"][i][r][c],
                "inverse bind");
    }
    for (int selected = 0; selected < 2; ++selected) {
      auto v = dataset_skin_vertices(
          m, skin, G,
          selected ? std::optional<std::vector<size_t>>({3, 0, 2})
                   : std::nullopt);
      auto ref = j[selected ? "selected" : "skinned"];
      for (size_t t = 0; t < v.size(); ++t)
        for (size_t i = 0; i < v[t].size(); ++i)
          for (int k = 0; k < 3; ++k)
            check(v[t][i][k], ref[t][i][k], "skin");
    }
    auto root = std::filesystem::path(argv[1]).parent_path();
    for (auto name : {"cubic", "sparse", "bad-mode"}) {
      bool rejected = false;
      try {
        DatasetGlbScene x(root / (std::string(name) + ".glb"));
        x.mesh(0);
      } catch (const std::exception &) {
        rejected = true;
      }
      if (!rejected)
        throw std::runtime_error(std::string("accepted ") + name);
    }
    std::cout << count << " scalars, " << bad << " mismatches\n";
    for (auto &[k, v] : badby)
      std::cout << k << ": " << v << '\n';
    return bad ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
