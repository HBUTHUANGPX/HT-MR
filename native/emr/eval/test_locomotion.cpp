// Exercise independent metric definitions without requiring licensed body data.
#include "locomotion.cpp"
// Include the CLI implementation to exercise its internal shared-result loader.
// The CLI entry point itself is not called by this test.
#ifndef HTMR_EMR_SOURCE_ROOT
#define HTMR_EMR_SOURCE_ROOT "."
#endif
#include "locomotion_cli.cpp"
#include <iostream>
#include <limits>
#include <unistd.h>

void shared_fps_regressions() {
  using namespace htmr::emr;
  auto dir = std::filesystem::temp_directory_path() /
             ("htmr-eval-fps-" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  struct Cleanup {
    std::filesystem::path path;
    ~Cleanup() {
      std::error_code ec;
      std::filesystem::remove_all(path, ec);
    }
  } cleanup{dir};
  auto scalar = [](double x) {
    std::vector<std::byte> bytes(sizeof(x));
    std::memcpy(bytes.data(), &x, sizeof(x));
    return umr::make_array("<f8", {}, false, std::move(bytes));
  };
  std::vector<double> q{0, 0, 1, 1, 0, 0, 0, 0};
  std::vector<std::byte> bytes(q.size() * sizeof(double));
  std::memcpy(bytes.data(), q.data(), bytes.size());
  umr::Cache cache{
      {"format", umr::unicode_scalar("emr_result_v1")},
      {"robot", umr::unicode_scalar("fixture")},
      {"base_link", umr::unicode_scalar("pelvis")},
      {"method", umr::unicode_scalar("test")},
      {"reference", umr::unicode_scalar("motion.npz")},
      {"reference_root", umr::unicode_scalar("data")},
      {"qpos", umr::make_array("<f8", {1, 8}, false, std::move(bytes))},
      {"joint_names", umr::unicode_strings({"joint"})},
      {"reference_start", scalar(0)},
      {"meta_json", umr::unicode_scalar("{}")},
      {"fps", scalar(30)}};
  auto path = dir / "result.npz";
  // Restoring the <= 0 guard accepts NaN and fails this rejection check.
  for (double fps : {std::numeric_limits<double>::quiet_NaN(), 0., -1.}) {
    cache.back().second = scalar(fps);
    umr::save_cache(path, cache, true);
    bool rejected = false;
    try {
      (void)load_any(path);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    if (!rejected)
      throw std::runtime_error("shared result accepted invalid fps");
  }
  // All unsigned widths and both byte orders must load as the literal 30 FPS.
  // A float64 control also detects a broken fixture or unrelated loader
  // failure.
  cache.back().second = scalar(30);
  umr::save_cache(path, cache, true);
  if (load_any(path).fps != 30.)
    throw std::runtime_error("float64 FPS control failed");
  for (size_t width : {1, 2, 4, 8}) {
    for (char endian : {'<', '>'}) {
      std::vector<std::byte> data(width, std::byte{0});
      data[endian == '>' ? width - 1 : 0] = std::byte{30};
      cache.back().second =
          umr::make_array(std::string(1, endian) + "u" + std::to_string(width),
                          {}, false, std::move(data));
      umr::save_cache(path, cache, true);
      const auto result = load_any(path);
      if (result.fps != 30. || result.q.rows() != 1 || result.q.cols() != 8)
        throw std::runtime_error("unsigned FPS shared result failed");
    }
  }
}
int main() {
  shared_fps_regressions();
  using namespace htmr::emr::eval;
  auto check = [](bool x) {
    if (!x)
      throw std::runtime_error("locomotion metric regression");
  };
  check(std::abs(percentile({0, 1, 2, 3}, 25) - .75) < 1e-12);
  check(std::isnan(percentile({}, 95)));
  Matrix cubic(5, 1);
  for (int i = 0; i < 5; ++i)
    cubic(i, 0) = i * i * i;
  check((diff(cubic, 3, 2).array() == 48).all());
  check(diff(cubic.topRows(2), 3, 30).rows() == 0);
  check(std::abs(angle(Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY()) -
                 90) < 1e-12);
  check(std::abs(wrap(3 * 3.141592653589793) - (-3.141592653589793)) < 1e-12);
  GeometryTrajectory g;
  g.floor_pen_body = Eigen::VectorXd::Zero(3);
  g.self_pen = Eigen::VectorXd::Zero(3);
  for (int s = 0; s < 2; ++s) {
    g.foot_radius[s] = Eigen::VectorXd::Zero(1);
    for (int t = 0; t < 3; ++t) {
      Matrix p(1, 3);
      p << t * .01, s, (-.001 - t * .001);
      g.foot_points[s].push_back(p);
    }
  }
  g.floor_pen_body[2] = .006;
  g.self_pen[1] = .002;
  g.self_pairs[{"later", "tie"}] = 1;
  g.self_pairs[{"earlier", "tie"}] = 1;
  g.self_pair_order = {{"later", "tie"}, {"earlier", "tie"}};
  Json row = Json::object(), extra = Json::object();
  auto ground = contacts(g, Matrix::Ones(3, 2), 30, row, extra, "");
  check(std::abs(row["foot_pen_frac"].get<double>() - 2. / 3) < 1e-12);
  check(std::abs(row["foot_pen_frac_2mm"].get<double>() - 1. / 3) < 1e-12);
  check(row["foot_pen_frac_3mm"] == 0.);
  check(std::abs(row["skate_joint_mps"].get<double>() - .3) < 1e-12);
  check(row["float_frac"] == 0. && row["float_mean_m"] == 0.);
  check(extra["self_collision_pairs_top"][0]["bodies"][0] == "later");
  Json rows = {{{"n_frames", 2},
                {"ee_err_m", 1.},
                {"foot_pen_max_m", .02},
                {"step_events", 2}},
               {{"n_frames", 6},
                {"ee_err_m", 3.},
                {"foot_pen_max_m", .01},
                {"step_events", 3}}};
  auto a = summarize(rows), b = summarize(rows, true);
  check(a["ee_err_m"] == 2. && b["ee_err_m"] == 2.5);
  check(a["foot_pen_max_m"] == .02 && a["step_events"] == 5.);
  check(format_metric(Json(.125), "foot_pen_frac") == "12.50%");
  check(format_metric(Json(.002), "bench_foot_pen_max_m") == "2.0 mm");
  check(format_metric(Json(nullptr), "ee_err_m") == "n/a");
  std::cout << "locomotion threshold, derivative, contact and aggregation "
               "checks passed\n";
}
