#include "emr/human/numeric.hpp"
#include "bench_thumb.hpp"
#include "umr/array.hpp"
#include "umr/npy_header.hpp"
#include "umr/unicode.hpp"
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <zip.h>

using namespace htmr::emr;
namespace fs = std::filesystem;
namespace {
void check(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
umr::Array doubles(std::vector<size_t> shape, std::vector<double> values,
                   bool fortran = false) {
  std::vector<std::byte> data(values.size() * sizeof(double));
  std::memcpy(data.data(), values.data(), data.size());
  return umr::make_array("<f8", std::move(shape), fortran, std::move(data));
}
template <class F> void rejects(F &&f) {
  try {
    f();
  } catch (const std::exception &) {
    return;
  }
  throw std::runtime_error("invalid thumb map accepted");
}
void raw_npz(const fs::path &path, const std::vector<std::byte> &bytes) {
  auto zip = zipOpen64(path.c_str(), APPEND_STATUS_CREATE);
  check(zip != nullptr, "test archive create");
  int open = zipOpenNewFileInZip64(zip, "A.npy", nullptr, nullptr, 0, nullptr,
                                   0, nullptr, 0, 0, 0);
  check(open == ZIP_OK, "test archive member");
  check(zipWriteInFileInZip(zip, bytes.data(), bytes.size()) == ZIP_OK,
        "test archive write");
  check(zipCloseFileInZip(zip) == ZIP_OK && zipClose(zip, nullptr) == ZIP_OK,
        "test archive close");
}
} // namespace
int main(int argc, char **argv) {
  try {
    if (argc == 6 && (std::string(argv[1]) == "--reference" ||
                      std::string(argv[1]) == "--regression")) {
      auto robot = load_hand_robot_spec(argv[3], argv[4]);
      auto arrays = umr::load_cache_fields(argv[2], {"x", "theta"});
      Eigen::MatrixXd x, reference;
      for (const auto &[key, raw] : arrays) {
        auto a = umr::contiguous_array(raw);
        Eigen::MatrixXd m(a.shape.at(0), a.shape.at(1));
        for (int i = 0; i < m.rows(); ++i)
          for (int j = 0; j < m.cols(); ++j)
            m(i, j) = detail::numeric_value(a, a.fortran ? i + m.rows() * j
                                                         : i * m.cols() + j);
        if (key == "x")
          x = m;
        else
          reference = m;
      }
      Eigen::MatrixXd theta;
      if (std::string(argv[1]) == "--regression") {
        check(x.rows() % 4 == 0, "regression clip boundaries");
        theta.resize(reference.rows(), reference.cols());
        for (int i = 0; i < x.rows(); i += 4)
          theta.middleRows(i, 4) =
              solve_thumb_targets(robot, x.middleRows(i, 4));
        Eigen::VectorXd lo = Eigen::VectorXd::Constant(theta.cols(), -100),
                        hi = -lo;
        auto actual = fit_thumb_map(robot, x, theta, lo, hi),
             expected = fit_thumb_map(robot, x, reference, lo, hi);
        check((actual.map.A - expected.map.A).cwiseAbs().maxCoeff() <= 5e-6,
              "frozen regression A exceeds 5e-6");
        check((actual.map.b - expected.map.b).cwiseAbs().maxCoeff() <= 5e-6,
              "frozen regression b exceeds 5e-6");
      } else
        theta = solve_thumb_targets(robot, x);
      std::vector<double> values;
      for (int i = 0; i < theta.rows(); ++i)
        for (int j = 0; j < theta.cols(); ++j)
          values.push_back(theta(i, j));
      umr::save_result_npz(
          argv[5],
          {{"theta",
            doubles({size_t(theta.rows()), size_t(theta.cols())}, values)}},
          false);
      std::cout << "target max abs rad "
                << (theta - reference).cwiseAbs().maxCoeff() << " mean "
                << (theta - reference).cwiseAbs().mean() << '\n';
      return 0;
    }
    if (argc < 2)
      throw std::runtime_error(
          "usage: bench-thumb-test scratch [robot-config assets]");
    fs::path root = argv[1];
    fs::create_directories(root);
    HandRobotSpec spec;
    spec.name = "test";
    spec.fingers[0].joints = {"a", "b"};
    check(thumb_sample_indices(6, 3) == std::vector<int>({0, 2, 5}),
          "sample ties must round even");
    check(thumb_sample_indices(8, 3) == std::vector<int>({0, 4, 7}),
          "odd sample tie must round up");
    check(thumb_sample_indices(3, 36) == std::vector<int>({0, 1, 2}),
          "short clips keep every frame");
    rejects([] { thumb_sample_indices(0, 3); });
    Eigen::MatrixXd x = Eigen::MatrixXd::Zero(4, 12), theta(4, 2);
    x.col(0) << -3, -1, 1, 3;
    theta.col(0) = 2 * x.col(0).array() + .25;
    theta.col(1) = -x.col(0).array() - .5;
    Eigen::VectorXd lo = Eigen::VectorXd::Constant(2, -10), hi = -lo;
    auto fitted = fit_thumb_map(spec, x, theta, lo, hi, 1.);
    check(std::abs(fitted.map.A(0, 0) - 10. / 6) < 1e-12 &&
              std::abs(fitted.map.A(1, 0) + 5. / 6) < 1e-12,
          "ridge is normalized by sample count");
    check(std::abs(fitted.map.b[0] - .25) < 1e-12 &&
              std::abs(fitted.map.b[1] + .5) < 1e-12,
          "ridge must not penalize intercept");
    for (const auto &ext : {".json", ".npz", ".suffix"}) {
      auto path = save_thumb_map(fitted, root / (std::string("fitted") + ext));
      auto loaded = load_bench_thumb_map(spec, path, {});
      check(loaded.A == fitted.map.A && loaded.b == fitted.map.b,
            "fit export roundtrip");
    }
    Eigen::VectorXd bad = Eigen::VectorXd::Constant(4, -1);
    rejects([&] {
      fit_thumb_map(spec, x, theta, lo, hi, 1e-6, umr::Value::object(), bad);
    });
    rejects([&] { fit_thumb_map(spec, x, theta, lo, hi, -1); });
    const std::string json =
        R"({"A":[[1,0,0,0,0,0,0,0,0,0,0,0],[0,2,0,0,0,0,0,0,0,0,0,0]],"b":[0.25,-0.5],"joint_names":["a","b"],"meta":{"x_min":[-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1],"x_max":[1,1,1,1,1,1,1,1,1,1,1,1]}})";
    {
      std::ofstream f(root / "map.json");
      f << json;
    }
    auto j = load_bench_thumb_map(spec, root / "map.json", {});
    check(j.A(0, 0) == 1 && j.A(1, 1) == 2 && j.b[0] == .25 && j.b[1] == -.5,
          "JSON affine values changed");
    check(j.feature_min && j.feature_max && (*j.feature_min)[0] == -1 &&
              (*j.feature_max)[11] == 1,
          "JSON feature domain lost");
    std::vector<double> a(24, 0);
    a[0] = 1;
    a[13] = 2;
    umr::Cache arrays{
        {"A", doubles({2, 12}, a)},
        {"b", doubles({2}, {.25, -.5})},
        {"joint_names", umr::unicode_strings({"a", "b"})},
        {"meta",
         umr::unicode_scalar(
             R"({"x_min":[-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1],"x_max":[1,1,1,1,1,1,1,1,1,1,1,1]})")}};
    for (bool compressed : {false, true}) {
      fs::path path = root / (compressed ? "compressed.npz" : "map.npz");
      umr::save_result_npz(path, arrays, compressed);
      auto n = load_bench_thumb_map(spec, path, {});
      check(n.A == j.A && n.b == j.b && n.joints == j.joints && n.feature_min &&
                *n.feature_min == *j.feature_min,
            "NPZ map differs from JSON");
    }
    check(load_bench_thumb_map(spec, root / "map", {}).A == j.A,
          "omitted NPZ suffix");
    std::vector<double> fortran(24, 0);
    fortran[0] = 1;
    fortran[3] = 2;
    arrays[0].second = doubles({2, 12}, fortran, true);
    umr::save_result_npz(root / "fortran.npz", arrays, true);
    check(load_bench_thumb_map(spec, root / "fortran.npz", {}).A == j.A,
          "Fortran NPZ affine matrix");
    arrays[0].second = doubles({2, 12}, a);
    auto wrong = spec;
    wrong.fingers[0].joints = {"b", "a"};
    rejects([&] { load_bench_thumb_map(wrong, root / "map.json", {}); });
    arrays[1].second = doubles({1, 2}, {.25, -.5});
    umr::save_result_npz(root / "bad.npz", arrays, false);
    rejects([&] { load_bench_thumb_map(spec, root / "bad.npz", {}); });
    {
      std::ofstream f(root / "bad.json");
      f << R"({"A":[["bad",0,0,0,0,0,0,0,0,0,0,0]],"b":[0],"joint_names":["a"]})";
    }
    rejects([&] { load_bench_thumb_map(spec, root / "bad.json", {}); });
    arrays[1].second = doubles({2}, {.25, -.5});
    arrays[0].second = doubles(
        {2, 12},
        std::vector<double>(24, std::numeric_limits<double>::quiet_NaN()));
    umr::save_result_npz(root / "nonfinite.npz", arrays, true);
    rejects([&] { load_bench_thumb_map(spec, root / "nonfinite.npz", {}); });
    {
      std::ofstream f(root / "oversize.json");
      f.seekp(16 * 1024 * 1024);
      f.put(' ');
    }
    rejects([&] { load_bench_thumb_map(spec, root / "oversize.json", {}); });
    {
      std::ofstream f(root / "domain.json");
      f << R"({"A":[[1,0,0,0,0,0,0,0,0,0,0,0],[0,2,0,0,0,0,0,0,0,0,0,0]],"b":[0.25,-0.5],"joint_names":["a","b"],"meta":{"x_min":[-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1]}})";
    }
    rejects([&] { load_bench_thumb_map(spec, root / "domain.json", {}); });
    auto object = umr::make_npy_prefix("|O", {2, 12}, false);
    object.push_back(
        std::byte(0xff)); // Intentionally invalid pickle must never be decoded.
    raw_npz(root / "object.npz", object);
    bool refused_object = false;
    try {
      load_bench_thumb_map(spec, root / "object.npz", {});
    } catch (const std::invalid_argument &e) {
      refused_object =
          std::string(e.what()).find("object/pickle") != std::string::npos;
    }
    check(refused_object,
          "object array was not rejected before pickle decoding");
    std::cout << "JSON/NPZ loading, domains and rejection checks passed\n";
    if (argc == 4) {
      auto robot = load_hand_robot_spec(argv[2], argv[3]);
      auto first = load_bench_thumb_map(robot, "synthetic", root / robot.name);
      check(first.A.rows() == int(robot.fingers[0].joints.size()) &&
                first.A.cols() == 12 && first.A.allFinite() &&
                first.b.allFinite() && first.feature_min && first.feature_max,
            "invalid fitted map");
      auto cache = root / robot.name / "thumb_maps" /
                   ("thumb_map_" + robot.name + ".npz");
      auto before = fs::last_write_time(cache);
      auto second = load_bench_thumb_map(robot, "synthetic", root / robot.name);
      check(first.A == second.A && first.b == second.b &&
                before == fs::last_write_time(cache),
            "cache was changed or rewritten on a hit");
      {
        std::ofstream f(cache);
        f << "corrupt cache";
      }
      auto repaired =
          load_bench_thumb_map(robot, "synthetic", root / robot.name);
      check(first.A == repaired.A && first.b == repaired.b,
            "corrupt cache did not rebuild deterministically");
      std::cout << robot.name << " native synthetic fit/cache passed\n";
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
