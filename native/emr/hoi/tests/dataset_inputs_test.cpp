#include "dataset_inputs.hpp"
#include <bit>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
using namespace htmr::emr::hoi;
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("original component fixture required");
    nlohmann::json j;
    std::ifstream(argv[1]) >> j;
    ManoMatrix p(j["arctic_parameters"].size(), 7);
    for (int i = 0; i < p.rows(); ++i)
      for (int k = 0; k < 7; ++k)
        p(i, k) = j["arctic_parameters"][i][k];
    auto poses = arctic_object_body_poses(p);
    size_t compared = 0;
    for (int side = 0; side < 2; ++side)
      for (size_t t = 0; t < poses[side].size(); ++t)
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) {
            double expected =
                j["arctic_poses"][side ? "top" : "bottom"][t][r][c];
            if (std::bit_cast<uint64_t>(poses[side][t](r, c)) !=
                std::bit_cast<uint64_t>(expected)) {
              std::cerr << "pose " << side << " frame " << t << " (" << r << ","
                        << c << ") " << std::hexfloat << poses[side][t](r, c)
                        << " != " << expected << "\n";
              return 1;
            }
            ++compared;
          }
    for (auto &c : j["frames"]) {
      auto a = c["args"];
      if (dataset_source_frames(a[0], a[1], a[2], a[3], a[4]) !=
          c["expected"].get<std::vector<int64_t>>())
        throw std::runtime_error("frame selection mismatch");
    }
    RawMesh mesh;
    mesh.vertices = {Vec3(0, 0, 0), Vec3(1, 0, 0), Vec3(0, 1, 0),
                     Vec3(0, 0, 1)};
    mesh.faces = {{0, 1, 2}, {1, 2, 3}};
    std::vector<int64_t> labels{1, 1, 0, 0};
    auto parts = arctic_object_mesh_parts(mesh, labels);
    if (parts[0].vertices.size() != 3 || parts[1].vertices.size() != 3 ||
        parts[1].vertices[0] != mesh.vertices[1] ||
        parts[1].faces[0] != Eigen::Vector3i(0, 1, 2))
      throw std::runtime_error("majority partition/remap");
    std::cout << compared
              << " original pose scalars byte exact; frame and partition "
                 "contracts passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
