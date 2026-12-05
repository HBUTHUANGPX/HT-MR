#include "bvh_io.hpp"
#include "roots.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      return 2;
    namespace fs = std::filesystem;
    auto dir = fs::absolute(argv[1]);
    fs::create_directories(dir);
    auto path = dir / "channels.bvh";
    std::ofstream(path)
        << "HIERARCHY\nROOT root\n{\n OFFSET 1 2 3\n CHANNELS 6 Xposition "
           "Yposition Zposition Zrotation Xrotation Yrotation\n JOINT child\n "
           "{\n OFFSET 10 0 0\n CHANNELS 3 Zrotation Xrotation Yrotation\n End "
           "Site\n {\n OFFSET 0 3 0\n }\n }\n}\nMOTION\nFrames: 3\nFrame Time: "
           "0.033333\n0 100 0 90 0 0 0 0 0\n0 110 0 0 0 0 0 0 0\n0 120 0 0 0 0 "
           "0 0 0\n";
    auto m = htmr::emr::data::load_bvh(path);
    auto check = [](bool v) {
      if (!v)
        throw std::runtime_error("BVH/roots regression");
    };
    check(m.num_frames() == 3 && m.names.size() == 2 && m.fps == 30);
    check((m.pos[1] - Eigen::Vector3d(0, 0, 1.1)).norm() < 1e-14);
    auto sliced = htmr::emr::data::load_bvh(path, htmr::emr::data::Y_UP_TO_Z_UP,
                                            .01, -2, {}, 2);
    check(sliced.num_frames() == 1 && sliced.fps == 15);
    auto backwards = htmr::emr::data::load_bvh(
        path, htmr::emr::data::Y_UP_TO_Z_UP, .01, -1, {}, -1);
    check(backwards.num_frames() == 3 && backwards.pos[0][2] == 1.2);
    std::ifstream in(path);
    std::string text{std::istreambuf_iterator<char>(in), {}};
    auto [names, pos] = htmr::emr::data::bvh_fk(text);
    check(names.size() == 2 &&
          (pos[1] - Eigen::Vector3d(0, 110, 0)).norm() < 1e-12);
    setenv("EMR_DATA_DIR", "relative-data", 1);
    auto r = htmr::emr::data::roots(dir);
    check(r.data == dir / "relative-data");
    check(htmr::emr::data::rel(r.data / "raw/a", r) == "raw/a");
    check(htmr::emr::data::rel("/arbitrary/outside/file.npz", r) == "file.npz");
    fs::create_directories(r.data);
    fs::create_directories(dir / "physical");
    fs::remove(r.data / "linked");
    fs::create_directory_symlink(dir / "physical", r.data / "linked");
    check(htmr::emr::data::rel(r.data / "linked/a", r) == "linked/a");
    check(htmr::emr::data::git_commit(dir / "missing") == "unknown");
    std::cout << "BVH and roots regression passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
