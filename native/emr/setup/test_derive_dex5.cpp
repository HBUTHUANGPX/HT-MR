#include "derive_dex5.hpp"
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
using namespace htmr::emr;
using namespace htmr::emr::setup::dex5_detail;
void check(bool value, const char *message) {
  if (!value)
    throw std::runtime_error(message);
}
namespace {
void output_isolation() {
  namespace fs = std::filesystem;
  struct Fixture {
    fs::path root, cwd = fs::current_path();
    std::optional<std::string> assets;
    std::streambuf *errors = std::cerr.rdbuf();
    Fixture() {
      if (const char *value = std::getenv("EMR_ASSETS_DIR"))
        assets = value;
      std::string pattern =
          (fs::temp_directory_path() / "dex5-isolation-XXXXXX").string();
      const char *directory = ::mkdtemp(pattern.data());
      check(directory != nullptr, "create isolated temporary directory");
      root = directory;
    }
    ~Fixture() {
      std::cerr.rdbuf(errors);
      fs::current_path(cwd);
      if (assets)
        ::setenv("EMR_ASSETS_DIR", assets->c_str(), 1);
      else
        ::unsetenv("EMR_ASSETS_DIR");
      std::error_code ignored;
      fs::remove_all(root, ignored);
    }
  } fixture;
  auto assets = fixture.root / "assets";
  auto source = assets / "vendor" / "sentinel";
  fs::create_directories(source.parent_path());
  {
    std::ofstream out(source);
    out << "unchanged vendor\n";
  }
  auto timestamp = fs::last_write_time(source);
  fs::create_directory(fixture.root / "cwd");
  fs::current_path(fixture.root / "cwd");
  check(::setenv("EMR_ASSETS_DIR", assets.c_str(), 1) == 0,
        "set isolated assets root");
  // No geometry fixture: the containment error must precede source reads and
  // writes.
  for (std::string destination :
       {std::string("../escaped"), std::string("nested/../../escaped"),
        (fixture.root / "assets-sibling" / "escaped").string()}) {
    std::string program = "derive-dex5", src = "--src", vendor = "vendor",
                dst = "--dst";
    char *args[]{program.data(), src.data(), vendor.data(), dst.data(),
                 destination.data()};
    std::ostringstream errors;
    std::cerr.rdbuf(errors.rdbuf());
    int status = htmr::emr::setup::derive_dex5_main(5, args);
    std::cerr.rdbuf(fixture.errors);
    check(status == 2 &&
              errors.str().find("output URDF must be beneath assets root") !=
                  std::string::npos,
          "reject outside-assets destination before reading geometry");
    check(!fs::exists(fixture.root / "escaped") &&
              !fs::exists(fixture.root / "assets-sibling") &&
              !fs::exists(assets / "nested"),
          "invalid destination leaves no output directories");
    size_t entries = 0;
    for (const auto &entry : fs::recursive_directory_iterator(assets)) {
      check(entry.path() == source.parent_path() || entry.path() == source,
            "invalid destination leaves no assets products");
      ++entries;
    }
    std::ifstream in(source);
    std::string contents{std::istreambuf_iterator<char>(in), {}};
    check(entries == 2 && contents == "unchanged vendor\n" &&
              fs::last_write_time(source) == timestamp,
          "invalid destination preserves source contents and timestamp");
  }
}
} // namespace
int main(int argc, char **argv) {
  try {
    output_isolation();
    if (argc == 2 && std::string(argv[1]) == "--isolation-only") {
      std::cout << "Dex5 output isolation tests passed\n";
      return 0;
    }
    char program[] = "derive-dex5", option[] = "--src", next[] = "--dst";
    char *missing[]{program, option, next};
    check(htmr::emr::setup::derive_dex5_main(3, missing) == 2,
          "CLI rejects option as missing value");
    // Trimesh removes the higher-degree endpoint of every close pair, choosing
    // the lower original index on degree ties. This differs from greedy
    // thinning.
    HandPoints p{{0, 0, 0}, {.5, 0, 0}, {1, 0, 0}, {3, 0, 0}};
    auto kept = remove_close(p, .6);
    check(kept.size() == 3 && kept[0] == p[0] && kept[1] == p[2] &&
              kept[2] == p[3],
          "degree-based even sampling");
    check(remove_close({{0, 0, 0}, {1, 0, 0}}, 1).front() ==
              Eigen::Vector3d(1, 0, 0),
          "inclusive radius and lower-index tie rejection");
    HandPoints corners;
    for (double x : {0., .02})
      for (double y : {0., .02})
        for (double z : {0., .02})
          corners.emplace_back(x, y, z);
    auto hull = convex_shell(corners);
    check(hull.faces.size() == 12 && hull.vertices.size() == 8,
          "cube convex shell topology");
    check(std::abs(volume(hull) - 8e-6) < 1e-18, "outward hull volume");
    check((tip_offset(hull) - Eigen::Vector3d(.02, .01, .01)).norm() < 1e-16,
          "strict distal tip band mean");
    auto cap = fingertip_cap(hull);
    check(cap.faces.size() == 2 && std::abs(area(cap) - .0004) < 1e-16,
          "distal cap face filtering");
    auto palm = slab_union(hull);
    check(!palm.faces.empty() &&
              std::abs(volume(palm) - 7.996749994865779e-6) < 1e-15,
          "sampled slabs form watertight manifold union");
    bool rejected = false;
    try {
      slab_union(hull, 1, 0);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    check(rejected, "reject zero slab width");
    std::cout
        << "Dex5 sampling, hull, tip, cap, and manifold slab tests passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
