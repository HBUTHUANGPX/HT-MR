#include "emr/dexterous/bench_input.hpp"
#include "emr/dexterous/hand_metrics.hpp"
#include "certified_geometry.hpp"
#include "umr/unicode.hpp"
#include <ATen/Parallel.h>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <random>
#include <unistd.h>
using namespace htmr::emr;
namespace C = htmr::emr::certified;
namespace fs = std::filesystem;
void check(bool ok, const char *why) {
  if (!ok)
    throw std::runtime_error(why);
}
template <class T>
umr::Array array(std::vector<T> v, std::vector<size_t> shape,
                 const char *dtype) {
  std::vector<std::byte> b(v.size() * sizeof(T));
  if (!b.empty())
    std::memcpy(b.data(), v.data(), b.size());
  return umr::make_array(dtype, std::move(shape), false, std::move(b));
}
HandMesh box(bool open) {
  HandMesh m;
  m.vertices = {{0, 0, 0},   {.02, 0, 0},   {.02, .02, 0},   {0, .02, 0},
                {0, 0, .02}, {.02, 0, .02}, {.02, .02, .02}, {0, .02, .02}};
  m.faces = {{0, 2, 1}, {0, 3, 2}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6},
             {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
  if (!open) {
    m.faces.push_back({4, 5, 6});
    m.faces.push_back({4, 6, 7});
  }
  return m;
}
int main(int argc, char **argv) try {
  at::set_num_threads(1);
  auto dir = fs::temp_directory_path() /
             ("htmr-certified-test-" + std::to_string(getpid()));
  fs::create_directories(dir);
  struct Cleanup {
    fs::path p;
    ~Cleanup() {
      std::error_code ec;
      fs::remove_all(p, ec);
    }
  } cleanup{dir};
  setenv("EMR_GEOMETRY_CACHE", (dir / "geometry").c_str(), 1);
  auto m = box(false);
  // Catches an inward lower/upper rounding or omitted cover radius.
  auto bounds = C::SurfaceBounds::build(m, .002);
  HandPoints points = {{.01, .01, .01},
                       {.01, .01, .0245},
                       {-.0046, .01, .01},
                       {0, 0, 0},
                       {1, 1, 1}};
  const std::vector<double> exact = {.01, .0045, .0046, 0,
                                     std::sqrt(3. * .98 * .98)};
  for (auto reach : {std::optional<double>{}, std::optional<double>{.007}}) {
    auto got = bounds.bounds(points, reach);
    for (size_t i = 0; i < points.size(); ++i)
      check(got.lower[i] <= exact[i] + 1e-15 &&
                got.upper[i] >= exact[i] - 1e-15,
            "distance not bracketed");
  }
  auto again = C::SurfaceBounds::from_npz_dict(bounds.to_npz_dict());
  check(bounds.bounds(points).lower == again.bounds(points).lower,
        "surface cache changed bounds");
  check(bounds.bounds(points).upper == again.bounds(points).upper,
        "surface cache changed upper bounds");
  C::save_cached("surface_bounds", "fixture", 10000, bounds.to_npz_dict());
  check(C::load_cached("surface_bounds", "fixture", 10000).has_value(),
        "disk cache missing");
  check(!C::load_cached("surface_bounds", "fixture", 9999),
        "small mesh wrote/read disk cache");
  {
    std::ofstream bad(dir / "geometry/surface_bounds_corrupt.npz");
    bad << "not a zip";
  }
  check(!C::load_cached("surface_bounds", "corrupt", 10000),
        "corrupt cache not a miss");
  auto changed = m;
  changed.vertices[0].x() += 1e-9;
  check(C::geometry_key(m) != C::geometry_key(changed),
        "geometry key ignores vertex mutation");
  // Independent solid-box answers catch winding sign and closed-cap mistakes.
  auto wn = C::winding_number({{.01, .01, .01}, {.03, .01, .01}}, m);
  check(std::abs(wn[0] - 1) < 1e-12 && std::abs(wn[1]) < 1e-12,
        "winding orientation");
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> draw(-.01, .03);
  HandPoints random;
  for (int i = 0; i < 1500; ++i)
    random.push_back({draw(rng), draw(rng), draw(rng)});
  for (int variant = 0; variant < 3; ++variant) {
    auto mesh = box(variant != 0);
    if (variant == 2)
      for (size_t i = 0; i < mesh.faces.size(); i += 3)
        std::swap(mesh.faces[i][0], mesh.faces[i][2]);
    C::WindingCap cap(mesh);
    auto reg = C::ChainRegions::build(mesh, cap);
    auto ref = C::winding_number(random, mesh);
    auto dec = reg.decide(random, cap);
    auto outside = cap.outside_box(random);
    size_t inside_count = 0, inside_certified = 0;
    HandPoints far;
    for (size_t i = 0; i < random.size(); ++i)
      if (outside[i])
        far.push_back(random[i]);
      else
        ++inside_count;
    auto far_dec = cap.decide(far);
    auto far_ref = C::winding_number(far, mesh);
    for (size_t i = 0; i < far.size(); ++i)
      if (far_dec[i] >= 0)
        check((far_dec[i] == 1) == (far_ref[i] > .5),
              "cap certified wrong answer");
    for (size_t i = 0; i < dec.size(); ++i)
      if (dec[i] >= 0) {
        if (!outside[i])
          ++inside_certified;
        check((dec[i] == 1) == (ref[i] > .5), "chain certified wrong answer");
      }
    check(inside_certified > inside_count / 2,
          "chain failed to certify most in-box points");
    auto reload = C::ChainRegions::from_npz_dict(reg.to_npz_dict());
    check(reload.decide(random, cap) == dec,
          "chain roundtrip changed decisions");
    setenv("EMR_CERTIFIED_GEOMETRY", "0", 1);
    auto plain = C::exact_winding_inside(random, mesh);
    setenv("EMR_CERTIFIED_GEOMETRY", "1", 1);
    auto fast = C::exact_winding_inside(random, mesh);
    check(plain == fast, "exact/certified winding mismatch");
  }
  // These invoke the actual production hooks used by preparation and scoring,
  // catching a ScopedMode that sets only an environment flag or fails to
  // restore.
  check(C::active_accelerators == nullptr,
        "default geometry unexpectedly accelerated");
  for (bool open : {false, true}) {
    auto mesh = box(open);
    std::vector<HandPoints> surface{random, points};
    auto reference = hand_metrics_penetration(surface, {mesh, {}}, 42);
    std::vector<HandPoints> same_count{random, random};
    HandObjectBody body{
        mesh, {Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Identity()}, {}};
    body.poses[1](0, 3) = .003;
    auto weights =
        hand_proximity_contact(same_count, {body}, .0045, 42).weights;
    {
      C::ScopedMode mode(true);
      check(C::active_accelerators && C::active_accelerators->weights &&
                C::active_accelerators->penetration,
            "mode did not install production accelerators");
      auto got = C::active_accelerators->weights(same_count, {body}, .0045);
      check((got.array() == weights.array()).all(),
            "production accelerated contact differs from exact");
      auto actual = hand_metrics_penetration(surface, {mesh, {}}, 42);
      check(actual == reference,
            "production accelerated Eq18 differs from exact");
      {
        C::ScopedMode exact(false);
        check(!C::active_accelerators, "nested exact mode retained callbacks");
      }
      check(C::active_accelerators, "nested mode failed to restore callbacks");
    }
    check(!C::active_accelerators,
          "ScopedMode leaked callbacks into legacy caller");
  }
  auto shared_bounds = C::surface_bounds(m, .002);
  check(shared_bounds == C::surface_bounds(m, .002), "surface memo miss");
  check(C::winding_cap(m)->num_boundary_edges == 0,
        "closed cap has boundary edges");
  check(C::chain_regions(m)->decide({{.01, .01, .01}}, *C::winding_cap(m))[0] ==
            1,
        "cached region did not identify box interior");
  // Plane distance is 1-Lipschitz; upper-face lookup must hit the last cell.
  auto grid = C::UpperGrid::build(
      [](const HandPoints &p) {
        std::vector<double> d;
        for (auto &v : p)
          d.push_back(std::abs(v.z()));
        return d;
      },
      Eigen::Vector3d::Zero(), Eigen::Vector3d(.02, .02, .02), .003);
  auto ub =
      grid({{0, 0, 0}, {.02, .02, .02}, {.012, .017, .009}, {-.001, 0, 0}});
  check(ub[0] >= 0 && ub[1] >= .02 && ub[2] >= .009 && std::isinf(ub[3]),
        "grid bound or boundary lookup");
  check(C::UpperGrid::from_npz_dict(grid.to_npz_dict())(points) == grid(points),
        "upper grid cache roundtrip");
  // An entire extra cell used to alias the last cell and underestimate the
  // distance. Only the actual upper face may be clamped into that cell.
  auto one_cell = C::UpperGrid::build(
      [](const HandPoints &p) {
        std::vector<double> d;
        for (const auto &v : p)
          d.push_back(std::abs(v.x()));
        return d;
      },
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Constant(.002), .002);
  for (const auto &candidate :
       {one_cell, C::UpperGrid::from_npz_dict(one_cell.to_npz_dict())}) {
    auto edge = candidate({{.002, .001, .001}, {.0039, .001, .001}});
    check(std::isfinite(edge[0]) && edge[0] >= .002 && std::isinf(edge[1]),
          "upper grid certified a point beyond its box");
    for (int axis = 0; axis < 3; ++axis) {
      Eigen::Vector3d p = Eigen::Vector3d::Constant(.001);
      p[axis] = std::nextafter(.002, INFINITY);
      check(std::isinf(candidate({p})[0]),
            "upper grid accepted upper-face overshoot");
      p[axis] = std::nextafter(0., -INFINITY);
      check(std::isinf(candidate({p})[0]),
            "upper grid accepted lower-face overshoot");
    }
  }
  auto shared_grid = C::upper_grid(
      m,
      [](const HandPoints &p) {
        std::vector<double> d;
        for (auto &v : p)
          d.push_back(std::abs(v.z()));
        return d;
      },
      "plane-test");
  check((*shared_grid)({{.01, .01, .01}})[0] >= .01,
        "cached upper grid not conservative");
  setenv("EMR_GEOMETRY_CACHE", "off", 1);
  check(!C::geometry_cache_dir(), "cache disable ignored");
  setenv("EMR_CERTIFIED_GEOMETRY", " FALSE ", 1);
  check(!C::certified_enabled(), "mode normalization ignored");
  setenv("EMR_CERTIFIED_GEOMETRY", "1", 1);
  auto a = array<double>({0., NAN, 2.}, {3}, "<f8"),
       b = array<float>({-0.f, NAN, 2.f}, {3}, "<f4");
  check(C::arrays_equal(a, b, true) && !C::arrays_equal(a, b, false),
        "array_equal NaN semantics");
  check(!C::arrays_equal(array<int64_t>({9007199254740992LL}, {1}, "<i8"),
                         array<int64_t>({9007199254740993LL}, {1}, "<i8")),
        "integer comparison lost precision");
  check(
      C::arrays_equal(umr::unicode_scalar("café"), umr::unicode_scalar("café")),
      "unicode comparison");
  // Comparison must ignore anchor metadata, select the matching run's cache,
  // report NaNs as equal only for AB/run, and notice a missing anchor key.
  fs::create_directories(dir / "a");
  fs::create_directories(dir / "b");
  fs::create_directories(dir / "cache");
  fs::create_directories(dir / "run");
  const std::string timing =
      R"({"clip":{"frames":2,"load_s":1,"extract_s":2,"score_s":{"method":3}}})";
  for (auto folder : {"a", "b"}) {
    std::ofstream f(dir / folder / "timings.json");
    f << timing;
  }
  umr::Cache clip{{"anchors_c", array<double>({1, 2}, {2}, "<f8")},
                  {"anchors_active", array<uint8_t>({1, 1}, {2}, "|b1")},
                  {"anchors_meta", umr::unicode_scalar("a")},
                  {"metrics_method_x", a}};
  umr::save_cache(dir / "a/clip.npz", clip, true);
  clip[2].second = umr::unicode_scalar("b");
  umr::save_cache(dir / "b/clip.npz", clip, true);
  umr::save_cache(dir / "run/clip.npz", clip, true);
  umr::save_cache(dir / "cache/clip_a.npz", clip, true);
  auto wrong = clip;
  wrong[0].second = array<double>({3, 4}, {2}, "<f8");
  umr::save_cache(dir / "cache/clip_z.npz", wrong, true);
  auto report =
      C::compare_directories(dir / "a", dir / "b", dir / "cache", dir / "run");
  check(report.clips == 1 && report.frames == 2 &&
            report.bad_ab.items.empty() && report.bad_cache.items.empty() &&
            report.bad_run.items.empty(),
        "comparison cache selection/NaNs/meta");
  clip.erase(clip.begin() + 1);
  umr::save_cache(dir / "a/clip.npz", clip, true);
  report =
      C::compare_directories(dir / "a", dir / "b", dir / "cache", dir / "run");
  check(report.bad_ab.items.size() == 1, "comparison missed missing array");
  check(report.report.find("[('clip', ['anchors_active'])]") !=
            std::string::npos,
        "comparison Python tuple repr");
  check(report.report.find("{\"ab\": {}, \"cache\": {}, \"run\": {}}") !=
            std::string::npos,
        "comparison Python JSON spacing");
  char command[] = "check-certified-geometry", badflag[] = "--typo";
  char *bad_argv[] = {command, badflag};
  check(certified_geometry_main(2, bad_argv) == 2, "unknown flag accepted");
  // Optional real raw-MANO fixture exercises the no-method serializer and
  // mode hookup all the way through native bench_input (no Python fixture
  // code).
  if (argc == 2) {
    setenv("EMR_GRAB_DIR", argv[1], 1);
    setenv("EMR_MANO_DIR", (fs::path(argv[1]) / "mano").c_str(), 1);
    setenv("EMR_CACHE_DIR", (dir / "must-not-write-anchor-cache").c_str(), 1);
    auto invoke = [&](std::vector<std::string> args) {
      std::vector<char *> p;
      for (auto &s : args)
        p.push_back(s.data());
      return certified_geometry_main(int(p.size()), p.data());
    };
    for (auto mode : {"exact", "certified"})
      check(invoke({command, "--mode", mode, "--out", (dir / mode).string(),
                    "--clips", "s1/fixture", "--pen-fill", "none"}) == 0,
            "uncached CLI extraction failed");
    auto extracted = C::compare_directories(
        dir / "exact", dir / "certified", dir / "must-not-write-anchor-cache");
    check(extracted.clips == 1 && extracted.bad_ab.items.empty(),
          "CLI exact/certified extracted anchors differ");
    check(!fs::exists(dir / "must-not-write-anchor-cache/grab_anchors"),
          "uncached CLI touched anchor cache");
    auto data = umr::load_cache(dir / "exact/s1_fixture.npz");
    check(data.size() == 7, "checker anchor-only NPZ schema");
    const std::string expected =
        R"({"force_unit": "N", "smooth_window": 11, "postprocess": {"min_on": 0.1, "min_off": 0.1, "onset_sync": 0.2, "pre_roll": 0.0, "onset_sync_mode": "last"}, "source_kind": "proximity"})";
    for (auto &[key, value] : data)
      if (key == "anchors_meta")
        check(umr::unicode_scalar_text(value) == expected,
              "checker metadata schema/JSON differs from Python");
    auto before = fs::last_write_time(dir / "exact/s1_fixture.npz");
    check(invoke({command, "--mode", "exact", "--out", (dir / "exact").string(),
                  "--clips", "s1/fixture", "--pen-fill", "none"}) == 0,
          "CLI resume failed");
    check(fs::last_write_time(dir / "exact/s1_fixture.npz") == before,
          "CLI resume rewrote clip");
    DexterousBenchInputOptions options;
    options.root = argv[1];
    options.mano_models = fs::path(argv[1]) / "mano";
    options.pen_fill = "none";
    options.cache_dir = dir / "bench-cache";
    auto fresh = prepare_dexterous_bench_input("s1/fixture", options);
    fs::path cache_file;
    for (auto &entry : fs::recursive_directory_iterator(options.cache_dir))
      if (entry.path().extension() == ".npz")
        cache_file = entry.path();
    check(!cache_file.empty(), "bench cache not written");
    auto cache = umr::load_cache(cache_file);
    auto names =
        std::find_if(cache.begin(), cache.end(), [](const auto &entry) {
          return entry.first == "anchors_region_names";
        });
    check(names != cache.end(), "bench cache missing region names");
    for (auto &[key, value] : data)
      if (key == "anchors_region_names")
        check(C::arrays_equal(value, names->second),
              "bench cache region order differs");
    cache.erase(names);
    umr::save_cache(cache_file, cache, true);
    auto old = prepare_dexterous_bench_input("s1/fixture", options);
    check(old.metadata.find("anchor_cache_hit")->json() == "true",
          "legacy cache missing region names is no longer readable");
  }
  std::cout << "certified geometry tests passed\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
