#include "raw_mesh.hpp"
#include <fstream>
#include <iostream>
#include <unistd.h>
using namespace htmr::emr::hoi;
int main() {
  auto dir = std::filesystem::temp_directory_path() /
             ("hoi-mesh-test-" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  try {
    auto p = dir / "test.ply";
    std::ofstream(p) << "ply\nformat ascii 1.0\nelement vertex 2\nproperty "
                        "float x\nproperty double y\nproperty float "
                        "z\nend_header\n0.1 0.1 -0.1\n0.2 0.3 0.4\n";
    auto v = load_raw_mesh_vertices(p);
    if (v.size() != 2 || v[0].x() != double(float(.1)) || v[0].y() != .1 ||
        v[0].z() != double(float(-.1)))
      throw std::runtime_error(
          "ASCII PLY must retain declared scalar precision");
    std::ofstream(p) << "ply\nformat binary_little_endian 1.0\nelement vertex "
                        "3\nproperty float x\nend_header\n";
    bool rejected = false;
    try {
      load_raw_mesh_vertices(p);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    if (!rejected)
      throw std::runtime_error("truncated PLY accepted");
    auto obj = dir / "test.obj";
    std::ofstream(obj) << "v 0.1 0.2 0.3\nv 0.1 0.2 0.3\nv -1 0 2\nf 1 2 3\n";
    v = load_raw_mesh_vertices(obj);
    if (v.size() != 3 || v[0] != v[1] || v[2].x() != -1)
      throw std::runtime_error("OBJ original order/duplicates lost");
    std::filesystem::remove_all(dir);
    return 0;
  } catch (const std::exception &e) {
    std::filesystem::remove_all(dir);
    std::cerr << e.what() << '\n';
    return 1;
  }
}
