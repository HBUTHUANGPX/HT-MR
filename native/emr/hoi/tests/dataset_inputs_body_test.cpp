#include "dataset_inputs.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 3 && argc != 4)
      throw std::runtime_error("fixture root and body models required");
    std::filesystem::path root = argv[1];
    NativeHoiInputOptions o;
    o.fps = 15;
    o.window = {{1, 9}};
    o.mano_models = root / "synthetic-mano";
    o.body_models = argv[2];
    auto x =
        load_arctic_hoi_input(root / "synthetic-arctic", "s01/box_use_01", o);
    if (!x.body || x.source_frames != std::vector<int64_t>{1, 3, 5, 7} ||
        x.raw_bodies.size() != 2 || x.articulation.rows() != 4)
      throw std::runtime_error("ARCTIC full input contract");
    nlohmann::json j;
    std::ifstream(root / "arctic-body-original.json") >> j;
    size_t count = 0, mismatch = 0;
    auto check = [&](double a, double b) {
      ++count;
      if (std::bit_cast<uint64_t>(a) != std::bit_cast<uint64_t>(b)) {
        if (mismatch++ < 4)
          std::cerr << count << " " << std::hexfloat << a << " != " << b
                    << "\n";
      }
    };
    auto &b = x.body->motion;
    if (argc == 4) {
      nlohmann::json dump;
      for (size_t t = 0; t < x.source_frames.size(); ++t)
        for (int k = 0; k < 55; ++k) {
          for (int d = 0; d < 3; ++d)
            dump["positions"][t][k][d] = b.positions[t * 55 + k][d];
          for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
              dump["rotations"][t][k][r][c] = b.rotations[t * 55 + k](r, c);
        }
      std::ofstream(argv[3]) << dump.dump();
    }
    for (size_t t = 0; t < x.source_frames.size(); ++t)
      for (int k = 0; k < 55; ++k) {
        for (int d = 0; d < 3; ++d)
          check(b.positions[t * 55 + k][d], j["positions"][t][k][d]);
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c)
            check(b.rotations[t * 55 + k](r, c), j["rotations"][t][k][r][c]);
      }
    nlohmann::json raw;
    std::ifstream(root / "arctic-raw-original.json") >> raw;
    if (raw.contains("object")) {
      auto mesh = [&](const RawMesh &m, const nlohmann::json &r) {
        if (m.vertices.size() != r["vertices"].size() ||
            m.faces.size() != r["faces"].size())
          throw std::runtime_error("raw closed mesh dimensions");
        for (size_t i = 0; i < m.vertices.size(); ++i)
          for (int k = 0; k < 3; ++k)
            check(m.vertices[i][k], r["vertices"][i][k]);
        for (size_t i = 0; i < m.faces.size(); ++i)
          for (int k = 0; k < 3; ++k)
            if (m.faces[i][k] != r["faces"][i][k])
              throw std::runtime_error("raw closed mesh face order");
      };
      auto poses = [&](const std::vector<Pose> &p, const nlohmann::json &r) {
        if (p.size() != r.size())
          throw std::runtime_error("raw closed pose frame count");
        for (size_t t = 0; t < p.size(); ++t)
          for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 4; ++k)
              check(p[t](i, k), r[t][i][k]);
      };
      mesh(x.object_mesh, raw["object"]);
      poses(x.object.object_poses, raw["object"]["poses"]);
      if (x.raw_bodies.size() != raw["object"]["parts"].size())
        throw std::runtime_error("raw closed parts count");
      for (size_t i = 0; i < x.raw_bodies.size(); ++i) {
        auto &r = raw["object"]["parts"][i];
        if (x.raw_bodies[i].name != r["name"].get<std::string>())
          throw std::runtime_error("raw closed part name");
        mesh(x.raw_bodies[i].mesh, r);
        poses(x.raw_bodies[i].poses, r["poses"]);
      }
    }
    std::cout << count << " raw body values; " << mismatch << " mismatches\n";
    return mismatch ? 1 : 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
