// External Python-oracle parity checker. This test never imports Python.
#include "bvh_io.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <stdexcept>

namespace {
namespace fs = std::filesystem;
using Json = nlohmann::json;
void require(bool ok, const std::string &message) {
  if (!ok) throw std::runtime_error(message);
}
Json read_json(const fs::path &path) {
  std::ifstream file(path);
  require(bool(file), "cannot read " + path.string());
  return Json::parse(file);
}
struct Errors {
  double maximum = 0, sum = 0;
  size_t count = 0;
  void add(double value) {
    require(std::isfinite(value), "non-finite comparison error");
    value = std::abs(value);
    maximum = std::max(maximum, value); sum += value; ++count;
  }
  Json check(double max_gate, double mean_gate, const std::string &label) const {
    const double mean = count ? sum / count : 0;
    Json result = {{"max", maximum}, {"mean", mean}, {"count", count},
                   {"max_gate", max_gate}, {"mean_gate", mean_gate}};
    require(maximum <= max_gate && mean <= mean_gate, label + ": " + result.dump());
    return result;
  }
};
// Quaternion atan2 avoids the loss of precision of acos(trace) near identity.
double angle_deg(Eigen::Quaterniond a, Eigen::Quaterniond b) {
  require(a.norm() > 0 && b.norm() > 0, "invalid zero rotation quaternion");
  a.normalize(); b.normalize();
  const Eigen::Quaterniond delta = a.conjugate() * b;
  return 2 * std::atan2(delta.vec().norm(), std::abs(delta.w())) * 180 / std::acos(-1.);
}
Eigen::Quaterniond rotvec(const double *p) {
  Eigen::Vector3d v(p[0], p[1], p[2]);
  const double length = v.norm();
  return length ? Eigen::Quaterniond(Eigen::AngleAxisd(length, v / length))
                : Eigen::Quaterniond::Identity();
}
Eigen::Quaterniond matrix(const double *p) {
  return Eigen::Quaterniond(Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(p));
}
Json compare_json(const Json &a, const Json &b, const std::string &label) {
  if (a.is_object()) {
    require(b.is_object() && a.size() == b.size(), label + ": JSON object keys");
    Json report = Json::object();
    for (auto it = a.begin(); it != a.end(); ++it) {
      require(b.contains(it.key()), label + ": missing " + it.key());
      if (it.key() == "wall_s") continue;
      // Each replay has a unique directory. Preserve the output filename contract.
      if (it.key() == "output") {
        require(it.value().is_string() && b.at(it.key()).is_string(), label + ": output type");
        require(fs::path(it.value().get<std::string>()).filename() ==
                    fs::path(b.at(it.key()).get<std::string>()).filename(), label + ": output filename");
        continue;
      }
      report[it.key()] = compare_json(it.value(), b.at(it.key()), label + "/" + it.key());
    }
    return report;
  }
  if (a.is_array()) {
    require(b.is_array() && a.size() == b.size(), label + ": JSON array shape");
    Json report = Json::array();
    for (size_t i = 0; i < a.size(); ++i)
      report.push_back(compare_json(a[i], b[i], label + "/" + std::to_string(i)));
    return report;
  }
  if (a.is_number_float()) {
    require(b.is_number(), label + ": numeric type");
    const double x = a.get<double>(), y = b.get<double>();
    require(std::isfinite(x) && std::isfinite(y), label + ": nonfinite JSON");
    Errors error; error.add(x - y);
    const bool degrees = label.find("deg") != std::string::npos;
    const bool millimeters = label.find("mm") != std::string::npos;
    return error.check(degrees ? .001 : millimeters ? .01 : 1e-5,
                       degrees ? .0001 : millimeters ? .001 : 1e-6, label);
  }
  require(a == b, label + ": JSON value mismatch " + a.dump() + " vs " + b.dump());
  return nullptr;
}
std::map<std::string, umr::Array> fields(const fs::path &path) {
  std::map<std::string, umr::Array> result;
  for (auto &[key, array] : umr::load_cache(path))
    require(result.emplace(key, array).second, path.string() + ": duplicate key " + key);
  return result;
}
Json compare_npz(const fs::path &expected, const fs::path &actual) {
  const auto a = fields(expected), b = fields(actual);
  require(a.size() == b.size(), expected.string() + ": NPZ key count");
  Json report = Json::object();
  for (const auto &[key, x] : a) {
    const std::string label = expected.filename().string() + "/" + key;
    require(b.contains(key), label + ": missing NPZ field");
    const auto &y = b.at(key);
    require(x.shape == y.shape, label + ": NPZ shape");
    require(x.dtype == y.dtype, label + ": NPZ dtype " + x.dtype + " vs " + y.dtype);
    report[key] = {{"shape", x.shape}, {"dtype", x.dtype}};
    if (key == "converter") {
      report[key]["json"] = compare_json(Json::parse(umr::unicode_scalar_text(x)),
                                         Json::parse(umr::unicode_scalar_text(y)), label);
    } else if (x.dtype.find('f') == std::string::npos) {
      // Exact logical values for Unicode arrays, integer metadata and booleans.
      const auto u = umr::contiguous_array(x), v = umr::contiguous_array(y);
      require(u.nbytes == v.nbytes && (!u.nbytes || std::memcmp(u.data, v.data, u.nbytes) == 0),
              label + ": discrete values");
    } else {
      const auto u = umr::array_tensor(x).to(at::kDouble).contiguous();
      const auto v = umr::array_tensor(y).to(at::kDouble).contiguous();
      require(at::isfinite(u).all().item<bool>() && at::isfinite(v).all().item<bool>(), label + ": nonfinite");
      const double *xp = u.data_ptr<double>(), *yp = v.data_ptr<double>();
      Errors error;
      if (key == "poses" || key == "joint_orient" || key == "local") {
        const bool mats = key != "poses";
        const int width = mats ? 9 : 3;
        require(u.numel() % width == 0, label + ": rotation dimensions");
        for (int64_t i = 0; i < u.numel(); i += width)
          error.add(angle_deg(mats ? matrix(xp + i) : rotvec(xp + i),
                              mats ? matrix(yp + i) : rotvec(yp + i)));
        report[key]["angle_deg"] = error.check(.001, .0001, label);
      } else {
        static const std::set<std::string> positions = {"transl", "rest_joints", "rest_ground_y",
            "ground_offset_m", "joints", "vertices", "rest_vertices"};
        const bool position = positions.contains(key);
        for (int64_t i = 0; i < u.numel(); ++i) error.add((xp[i] - yp[i]) * (position ? 1000 : 1));
        report[key][position ? "distance_mm" : "absolute"] =
            error.check(position ? .01 : 1e-5, position ? .001 : 1e-6, label);
      }
    }
  }
  return report;
}
Json compare_bvh(const fs::path &expected, const fs::path &actual) {
  using htmr::emr::data::load_bvh;
  const auto a = load_bvh(expected, Eigen::Matrix3d::Identity(), .01);
  const auto b = load_bvh(actual, Eigen::Matrix3d::Identity(), .01);
  require(a.names == b.names && a.parents == b.parents && a.fps == b.fps &&
              a.pos.size() == b.pos.size() && a.rot.size() == b.rot.size(), "BVH schema/fps mismatch");
  Errors positions, rotations;
  for (size_t i = 0; i < a.pos.size(); ++i) {
    for (int k = 0; k < 3; ++k) positions.add((a.pos[i][k] - b.pos[i][k]) * 1000);
    rotations.add(angle_deg(Eigen::Quaterniond(a.rot[i]), Eigen::Quaterniond(b.rot[i])));
  }
  return {{"fk_mm", positions.check(.01, .001, expected.string() + " FK")},
          {"global_rotation_deg", rotations.check(.001, .0001, expected.string() + " rotations")}};
}
std::set<fs::path> filenames(const fs::path &directory) {
  std::set<fs::path> result;
  for (const auto &entry : fs::directory_iterator(directory)) {
    require(entry.is_regular_file(), directory.string() + ": unexpected non-file entry");
    result.insert(entry.path().filename());
  }
  return result;
}
void seed(const fs::path &source, const fs::path &destination) {
  auto cache = umr::load_cache(source);
  bool found = false;
  for (auto &[key, array] : cache) if (key == "transl") {
    auto transl = umr::array_tensor(array);
    array = umr::tensor_array(transl + .123f); found = true;
  }
  require(found, "sentinel source has no transl");
  umr::save_result_npz(destination, cache, false);
}
// Real serialized-input mutation checks; no model assets or external oracle required.
void selftest(const fs::path &scratch, const fs::path &report_path) {
  require(!fs::exists(scratch), "selftest requires a fresh scratch directory");
  fs::create_directories(scratch);
  Json results = Json::object();
  auto rejected = [&](const std::string &name, const std::string &reason,
                      const std::function<void()> &check) {
    bool failed = false;
    try { check(); }
    catch (const std::exception &error) {
      require(std::string(error.what()).find(reason) != std::string::npos,
              name + ": rejected for wrong reason: " + error.what());
      results[name] = {{"status", "rejected"}, {"diagnostic", error.what()}};
      failed = true;
    }
    require(failed, name + ": checker accepted a deliberately invalid result");
  };
  auto baseline = []() -> umr::Cache {
    return {{"poses", umr::tensor_array(at::zeros({16, 77, 3}, at::kFloat))},
            {"transl", umr::tensor_array(at::zeros({64, 3}, at::kFloat))},
            {"joint_names", umr::unicode_strings({"Hips", "LeftFoot"})},
            {"fps", umr::tensor_array(at::scalar_tensor(30, at::kDouble))}};
  };
  const auto expected = scratch / "expected.npz", actual = scratch / "actual.npz";
  umr::save_result_npz(expected, baseline(), false);
  umr::save_result_npz(actual, baseline(), false);
  compare_npz(expected, actual);
  results["npz_positive_control"] = "passed";
  auto mutate = [&](const std::string &name, const std::string &reason,
                    const std::function<void(umr::Cache &)> &change) {
    auto data = baseline(); change(data);
    umr::save_result_npz(actual, data, false);
    rejected(name, reason, [&] { compare_npz(expected, actual); });
  };
  mutate("missing_field", "key count", [](auto &c) { c.pop_back(); });
  mutate("extra_field", "key count", [](auto &c) { c.emplace_back("unexpected", umr::unicode_scalar("x")); });
  mutate("renamed_field", "missing NPZ field", [](auto &c) { c[0].first = "wrong_poses"; });
  mutate("shape", "NPZ shape", [](auto &c) { c[1].second = umr::tensor_array(at::zeros({63, 3}, at::kFloat)); });
  mutate("dtype", "NPZ dtype", [](auto &c) { c[1].second = umr::tensor_array(at::zeros({64, 3}, at::kDouble)); });
  mutate("unicode_values", "discrete values", [](auto &c) { c[2].second = umr::unicode_strings({"Hips", "RghtFoot"}); });
  mutate("nonfinite", "nonfinite", [](auto &c) {
    auto value = at::zeros({64, 3}, at::kFloat);
    value.data_ptr<float>()[0] = std::numeric_limits<float>::quiet_NaN();
    c[1].second = umr::tensor_array(value);
  });
  // Max-only spikes keep the mean below its gate; mean-only shifts stay below max.
  for (const bool mean : {false, true}) {
    const std::string suffix = mean ? "mean_only" : "max_only";
    mutate("translation_" + suffix, "transl:", [mean](auto &c) {
      auto value = at::zeros({64, 3}, at::kFloat);
      if (mean) value.fill_(2e-6); else value.data_ptr<float>()[0] = 2e-5f;
      c[1].second = umr::tensor_array(value);
    });
    mutate("rotation_" + suffix, "poses:", [mean](auto &c) {
      auto value = at::zeros({16, 77, 3}, at::kFloat);
      float *p = value.data_ptr<float>();
      for (int i = 0; i < (mean ? 16 * 77 : 1); ++i)
        p[3 * i] = float((mean ? .0002 : .002) * std::acos(-1.) / 180);
      c[0].second = umr::tensor_array(value);
    });
  }
  const Json stats = {{"joint_err_mean_mm", 0.}, {"toe_lift_deg_max", 0.}, {"frames", 16}};
  compare_json(stats, stats, "summary");
  results["json_positive_control"] = "passed";
  rejected("json_missing_key", "object keys", [&] {
    auto changed = stats; changed.erase("frames"); compare_json(stats, changed, "summary");
  });
  rejected("json_discrete", "value mismatch", [&] {
    auto changed = stats; changed["frames"] = 17; compare_json(stats, changed, "summary");
  });
  rejected("json_mm_gate", "joint_err_mean_mm:", [&] {
    auto changed = stats; changed["joint_err_mean_mm"] = .002; compare_json(stats, changed, "summary");
  });
  rejected("json_degree_gate", "toe_lift_deg_max:", [&] {
    auto changed = stats; changed["toe_lift_deg_max"] = .0002; compare_json(stats, changed, "summary");
  });
  auto write_bvh = [](const fs::path &path, double position_cm, double degrees, bool all) {
    std::ofstream f(path);
    f << "HIERARCHY\nROOT Hips\n{\n OFFSET 0 0 0\n"
         " CHANNELS 6 Xposition Yposition Zposition Zrotation Yrotation Xrotation\n}\n"
         "MOTION\nFrames: 64\nFrame Time: 0.03333333333333333\n";
    f << std::setprecision(17);
    for (int i = 0; i < 64; ++i)
      f << "0 " << ((all || i == 0) ? position_cm : 0) << " 0 0 0 "
        << ((all || i == 0) ? degrees : 0) << '\n';
  };
  const auto bvh_a = scratch / "expected.bvh", bvh_b = scratch / "actual.bvh";
  write_bvh(bvh_a, 0, 0, false); write_bvh(bvh_b, 0, 0, false);
  compare_bvh(bvh_a, bvh_b); results["bvh_positive_control"] = "passed";
  for (const bool mean : {false, true}) {
    const std::string suffix = mean ? "mean_only" : "max_only";
    write_bvh(bvh_b, mean ? .0006 : .002, 0, mean);
    rejected("bvh_fk_" + suffix, " FK:", [&] { compare_bvh(bvh_a, bvh_b); });
    write_bvh(bvh_b, 0, mean ? .0002 : .002, mean);
    rejected("bvh_rotation_" + suffix, " rotations:", [&] { compare_bvh(bvh_a, bvh_b); });
  }
  std::ofstream report(report_path); require(bool(report), "cannot write selftest report");
  report << Json({{"status", "passed"}, {"checks", results}}).dump(2) << '\n';
  std::cout << "SOMA checker positive/negative validation passed: " << results.size() << " checks\n";
}
} // namespace
int main(int argc, char **argv) {
  Json report;
  try {
    require(argc == 4, "usage: EXPECTED_DIR ACTUAL_DIR REPORT_JSON | --seed SOURCE_NPZ DEST_NPZ | --selftest FRESH_SCRATCH REPORT_JSON");
    if (std::string(argv[1]) == "--selftest") { selftest(argv[2], argv[3]); return 0; }
    if (std::string(argv[1]) == "--seed") { seed(argv[2], argv[3]); return 0; }
    const fs::path expected = argv[1], actual = argv[2];
    const auto want = filenames(expected), got = filenames(actual);
    require(!want.empty() && want == got, "output file set mismatch or empty oracle");
    for (const auto &name : want) {
      if (name.extension() == ".npz") report[name.string()] = compare_npz(expected / name, actual / name);
      else if (name.extension() == ".json") report[name.string()] = compare_json(read_json(expected / name), read_json(actual / name), name.string());
      else if (name.extension() == ".bvh") report[name.string()] = compare_bvh(expected / name, actual / name);
      else throw std::runtime_error("unsupported oracle file " + name.string());
    }
    std::ofstream output(argv[3]); require(bool(output), "cannot write comparison report");
    output << Json({{"status", "passed"}, {"files", report}}).dump(2) << '\n';
    std::cout << "SOMA parity passed: " << expected.filename() << '\n';
    return 0;
  } catch (const std::exception &error) {
    if (argc == 4 && std::string(argv[1]) != "--seed") {
      std::ofstream output(argv[3]);
      output << Json({{"status", "failed"}, {"error", error.what()}, {"completed_files", report}}).dump(2) << '\n';
    }
    std::cerr << error.what() << '\n'; return 1;
  }
}
