// CPU/CUDA SMPL-X output comparison. --self-test needs no files or GPU.
// Every comparison first runs the same positive/negative in-memory checks.
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using J = nlohmann::json;
using Arrays = std::map<std::string, umr::Array>;
constexpr double angle_limit_deg = 0.001;
constexpr double translation_limit_mm = 0.01;
constexpr double auxiliary_limit = 1e-4;

void require(bool ok, const std::string& msg) {
  if (!ok) throw std::runtime_error(msg);
}

Arrays load(const char* path) {
  Arrays result;
  for (auto& [key, value] : umr::load_cache(path))
    require(result.emplace(key, value).second, "duplicate NPZ key: " + key);
  return result;
}

// umr::contiguous_array preserves Fortran order; explicitly normalize logical
// indexing for byte-exact integer and string comparisons across storage orders.
umr::Array logical_array(const umr::Array& raw) {
  auto a = umr::contiguous_array(raw);
  umr::validate_array(a);
  if (!a.fortran || a.shape.size() < 2) return a;
  require(a.dtype.size() > 1 && a.dtype[1] != 'O', "unsupported object dtype");
  std::vector<std::byte> bytes(a.nbytes);
  for (size_t i = 0; a.itemsize && i < a.nbytes / a.itemsize; ++i) {
    size_t remaining = i, offset = 0;
    for (size_t axis = a.shape.size(); axis-- > 0;) {
      offset += (remaining % a.shape[axis]) * size_t(a.strides[axis]);
      remaining /= a.shape[axis];
    }
    std::memcpy(bytes.data() + i*a.itemsize, a.data + offset, a.itemsize);
  }
  return umr::make_array(a.dtype,a.shape,false,std::move(bytes));
}

bool angular(const std::string& key) {
  return key == "poses" || key == "root_orient" || key == "pose_body";
}

// Validate layout before reading three components at a time. In particular,
// equal shapes on both sides do not establish that either shape is meaningful.
void physical_shape(const std::string& key, const umr::Array& a) {
  const auto& s = a.shape;
  if (key == "trans" || key == "root_orient")
    require(s.size() == 2 && s[0] > 0 && s[1] == 3, key + " layout: expected nonempty [T,3]");
  else if (key == "poses")
    require((s.size() == 3 && s[0] > 0 && s[1] > 0 && s[2] == 3) ||
            (s.size() == 2 && s[0] > 0 && s[1] > 0 && s[1] % 3 == 0),
            key + " layout: expected nonempty [T,J,3] or [T,3J]");
  else if (key == "pose_body")
    require(s.size() == 2 && s[0] > 0 && s[1] > 0 && s[1] % 3 == 0,
            key + " layout: expected nonempty [T,3J]");
}

Eigen::Quaterniond rotation(const double* v) {
  const Eigen::Vector3d axis(v[0], v[1], v[2]);
  const double norm = axis.stableNorm();
  require(std::isfinite(norm), "rotation norm nonfinite");
  return norm > 0 ? Eigen::Quaterniond(Eigen::AngleAxisd(norm, axis / norm))
                  : Eigen::Quaterniond::Identity();
}

void converter(const umr::Array& a, const umr::Array& b, J& field) {
  require(a.dtype.size() > 1 && b.dtype.size() > 1 &&
          a.dtype[1] == 'U' && b.dtype[1] == 'U', "converter dtype: expected Unicode");
  require(a.shape.empty() && b.shape.empty(), "converter layout: expected scalar JSON");
  auto x = J::parse(umr::unicode_scalar_text(a));
  auto y = J::parse(umr::unicode_scalar_text(b));
  require(x.is_object() && y.is_object(), "converter JSON must be an object");
  // Only the measured top-level fit duration is volatile. Keys, settings,
  // nested values and all other metadata must still match.
  require(x.contains("wall_s") == y.contains("wall_s"), "converter wall_s schema");
  if (!x.contains("wall_s"))
    require(a.dtype == b.dtype, "converter dtype without runtime exception");
  if (x.contains("wall_s")) {
    for (const auto* obj : {&x, &y})
      require(obj->at("wall_s").is_number() &&
              std::isfinite(obj->at("wall_s").get<double>()) &&
              obj->at("wall_s").get<double>() >= 0, "converter wall_s invalid runtime");
    field["runtime_wall_s"] = {{"cpu", x.at("wall_s")}, {"cuda", y.at("wall_s")}};
    x.erase("wall_s");
    y.erase("wall_s");
  }
  require(x == y, "converter stable metadata mismatch");
  field["unicode_width_exception"] = a.dtype != b.dtype;
}

J compare(const Arrays& cpu, const Arrays& cuda) {
  require(!cpu.empty(), "empty NPZ");
  require(cpu.size() == cuda.size(), "NPZ key count");
  require(cpu.contains("trans") &&
          (cpu.contains("poses") || (cpu.contains("root_orient") && cpu.contains("pose_body"))),
          "required physical fields: trans and poses (or root_orient plus pose_body)");
  J report = {{"fields", J::object()}, {"thresholds", {
      {"angle_deg", angle_limit_deg}, {"translation_mm", translation_limit_mm},
      {"auxiliary_absolute", auxiliary_limit}, {"ground_offset_m", 1e-5}}}};
  double angle = 0, translation = 0;
  bool passed = true;
  const auto& trans = cpu.at("trans");
  physical_shape("trans", trans);
  for (const auto& [key, raw_x] : cpu) {
    require(cuda.contains(key), "missing " + key);
    const auto& raw_y = cuda.at(key);
    // Canonicalize Fortran storage before byte/string comparison as well.
    auto x = logical_array(raw_x), y = logical_array(raw_y);
    umr::validate_array(x);
    umr::validate_array(y);
    require(x.shape == y.shape, key + " shape");
    auto& field = report["fields"][key];
    field = {{"shape", x.shape}, {"cpu_dtype", x.dtype}, {"cuda_dtype", y.dtype}};
    if (key == "converter") {
      converter(x, y, field);
      field["pass"] = true;
      continue;
    }
    require(x.dtype == y.dtype, key + " dtype");
    require(x.dtype.size() > 1, key + " malformed dtype");
    const char kind = x.dtype[1];
    if (angular(key) || key == "trans")
      require(kind == 'f', key + " physical dtype must be floating point");
    if (kind == 'U' || kind == 'S') {
      require(x.nbytes == y.nbytes &&
              (x.nbytes == 0 || std::memcmp(x.data, y.data, x.nbytes) == 0), key + " text");
      field["pass"] = true;
      continue;
    }
    require(kind == 'f' || kind == 'i' || kind == 'u' || kind == 'b', key + " unsupported dtype");
    if (angular(key) || key == "trans") {
      require(kind == 'f', key + " physical dtype must be floating point");
      physical_shape(key, x);
      require(x.shape[0] == trans.shape[0], key + " frame count differs from trans");
    }
    // Do not convert integers to double: >2^53 changes can otherwise disappear.
    if (kind != 'f') {
      const bool equal = x.nbytes == y.nbytes &&
          (x.nbytes == 0 || std::memcmp(x.data, y.data, x.nbytes) == 0);
      field["exact"] = equal;
      field["pass"] = equal;
      passed &= equal;
      continue;
    }
    auto tx = umr::array_tensor(x).to(at::kDouble).contiguous();
    auto ty = umr::array_tensor(y).to(at::kDouble).contiguous();
    require(at::isfinite(tx).all().item<bool>() && at::isfinite(ty).all().item<bool>(), key + " nonfinite");
    const double maximum = tx.numel() ? (tx - ty).abs().max().item<double>() : 0;
    require(std::isfinite(maximum), key + " nonfinite difference");
    field["finite"] = true;
    field["max_abs"] = maximum;
    bool within = false;
    if (angular(key)) {
      const auto* px = tx.data_ptr<double>();
      const auto* py = ty.data_ptr<double>();
      double local = 0;
      for (int64_t i = 0; i < tx.numel(); i += 3) {
        const double error = rotation(px + i).angularDistance(rotation(py + i)) * 180 / std::acos(-1.);
        require(std::isfinite(error), key + " nonfinite angular error");
        local = std::max(local, error);
      }
      angle = std::max(angle, local);
      field["max_geodesic_deg"] = local;
      within = local <= angle_limit_deg;
    } else if (key == "trans") {
      const auto* px = tx.data_ptr<double>();
      const auto* py = ty.data_ptr<double>();
      for (int64_t i = 0; i < tx.numel(); i += 3) {
        const double mm = std::hypot(px[i] - py[i], px[i+1] - py[i+1], px[i+2] - py[i+2]) * 1000;
        require(std::isfinite(mm), key + " nonfinite translation error");
        translation = std::max(translation, mm);
      }
      field["max_vector_mm"] = translation;
      within = translation <= translation_limit_mm;
    } else {
      const double tolerance = key == "ground_offset_z" || key == "ground_offset_m" ? 1e-5 : auxiliary_limit;
      field["absolute_tolerance"] = tolerance;
      within = maximum <= tolerance;
    }
    field["pass"] = within;
    passed &= within;
  }
  report["max_angle_deg"] = angle;
  report["max_translation_mm"] = translation;
  report["pass"] = passed;
  return report;
}

umr::Array doubles(const std::vector<size_t>& shape, const std::vector<double>& values) {
  std::vector<std::byte> bytes(values.size() * sizeof(double));
  if (!bytes.empty()) std::memcpy(bytes.data(), values.data(), bytes.size());
  return umr::make_array("<f8", shape, false, std::move(bytes));
}

// Deliberate mutations check the real compare() function, not a second formula.
// These synthetic inputs are test cases, never reference trajectories.
J self_test() {
  const double pi = std::acos(-1.);
  Arrays base{{"poses", doubles({1,1,3}, {0,0,0})},
              {"root_orient", doubles({1,3}, {0,0,0})},
              {"pose_body", doubles({1,3}, {0,0,0})},
              {"trans", doubles({1,3}, {0,0,0})},
              {"betas", doubles({1}, {0})},
              {"gender", umr::unicode_scalar("neutral")},
              {"converter", umr::unicode_scalar(R"({"tool":"fixture","wall_s":1})")}};
  J cases = J::array();
  auto check = [&](const std::string& name, const Arrays& a, const Arrays& b,
                   bool expected, const std::string& failure = "") {
    J result;
    try { result = compare(a,b); }
    catch (const std::exception& e) {
      require(!expected && !failure.empty() && std::string(e.what()).find(failure) != std::string::npos,
              "self-test " + name + " unexpected exception: " + e.what());
      cases.push_back({{"name",name},{"expected_pass",false},{"rejection",e.what()}});
      return;
    }
    require(failure.empty(), "self-test " + name + " did not reject malformed input");
    require(result.at("pass").get<bool>() == expected, "self-test " + name + " wrong verdict");
    cases.push_back({{"name",name},{"expected_pass",expected}});
  };
  check("identical", base, base, true);
  {
    auto a=base,b=base;
    a["betas"]=doubles({2,2},{1,2,3,4});
    auto storage=doubles({2,2},{1,3,2,4});
    std::vector<std::byte> bytes(storage.data,storage.data+storage.nbytes);
    b["betas"]=umr::make_array("<f8",{2,2},true,std::move(bytes));
    check("fortran_logical_order",a,b,true);
  }
  auto b = base;
  b["poses"] = doubles({1,1,3}, {0,0,2*pi});
  check("equivalent_full_turn", base, b, true);
  for (const std::string key : {"poses", "root_orient", "pose_body"}) {
    for (const bool above : {false,true}) {
      b = base;
      b[key] = doubles(base.at(key).shape, {0,0,(above?1.1:0.9)*angle_limit_deg*pi/180});
      check(key + (above?"_above_angle_limit":"_below_angle_limit"), base,b,!above);
    }
  }
  b=base; b["trans"]=doubles({1,3},{9e-6,0,0});
  check("below_translation_limit",base,b,true);
  b["trans"]=doubles({1,3},{8e-6,8e-6,0});
  check("vector_norm_exceeds_despite_each_component_below_limit",base,b,false);
  b=base; b["betas"]=doubles({1},{1.1e-4});
  check("auxiliary_value_mismatch",base,b,false);
  b=base; b["trans"]=doubles({3,1},{0,0,0});
  check("shape_mismatch",base,b,false,"trans shape");
  auto a=base; a["poses"]=doubles({1,4},{0,0,0,0});
  check("matching_malformed_rotation_shapes",a,a,false,"poses layout");
  a=base; a["trans"]=doubles({0,3},{});
  check("empty_translation",a,a,false,"trans layout");
  a=base; a["root_orient"]=doubles({2,3},{0,0,0,0,0,0});
  check("inconsistent_frame_counts",a,a,false,"frame count");
  b=base; b["trans"]=umr::make_array("<f4",{1,3},false,std::vector<std::byte>(12));
  check("dtype_mismatch",base,b,false,"trans dtype");
  a=base; a["poses"]=umr::make_array("<i8",{1,1,3},false,std::vector<std::byte>(24));
  check("matching_invalid_physical_dtype",a,a,false,"physical dtype");
  for (double value : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    for (const std::string key : {"poses","trans","betas"}) {
      b=base;auto values=key=="betas"?std::vector<double>{value}:std::vector<double>{value,0,0};
      b[key]=doubles(base.at(key).shape,values);
      check(key+"_cuda_nonfinite",base,b,false,"nonfinite");
      check(key+"_cpu_nonfinite",b,base,false,"nonfinite");
    }
  }
  a=base;
  // Valid [T,3] string storage must not bypass the physical dtype gate.
  a["trans"]=umr::make_array("<U1",{1,3},false,std::vector<std::byte>(12));
  check("string_translation_dtype",a,a,false,"physical dtype");
  a=base;a["poses"]=doubles({0,1,3},{});
  check("empty_rotation",a,a,false,"poses layout");
  a=base;a["trans"]=doubles({1,1,3},{0,0,0});
  check("matching_malformed_translation_shapes",a,a,false,"trans layout");
  a=base;a["poses"]=doubles({1,3},{0,0,0});
  check("flattened_rotation_layout",a,a,true);
  a=base;a.erase("poses");check("split_rotation_layout",a,a,true);
  a=base;b=base;a["ground_offset_z"]=doubles({}, {0});b["ground_offset_z"]=doubles({}, {1.1e-5});
  check("ground_offset_translation_limit",a,b,false);
  check("empty_archives",{}, {},false,"empty NPZ");
  a=base;a.erase("trans");check("missing_required_translation",a,a,false,"required physical fields");
  a=base;a.erase("poses");a.erase("pose_body");check("missing_required_angles",a,a,false,"required physical fields");
  b=base;b.erase("betas");check("key_count",base,b,false,"key count");
  b=base;b.emplace("renamed",b.at("betas"));b.erase("betas");
  check("same_count_different_keys",base,b,false,"missing betas");
  b=base;b["gender"]=umr::unicode_scalar("changed");check("text_mismatch",base,b,false,"gender text");
  b=base;b["converter"]=umr::unicode_scalar(R"({"tool":"fixture","wall_s":12.345})");
  check("runtime_only_unicode_width",base,b,true);
  b["converter"]=umr::unicode_scalar(R"({"tool":"changed","wall_s":1})");
  check("stable_converter_mismatch",base,b,false,"stable metadata");
  b=base;b["converter"]=doubles({}, {1});check("converter_dtype",base,b,false,"converter dtype");
  b=base;b["converter"]=umr::unicode_scalar(R"({"tool":"fixture","wall_s":"invalid"})");
  check("converter_invalid_runtime",base,b,false,"invalid runtime");
  b["converter"]=umr::unicode_scalar(R"({"tool":"fixture"})");
  check("converter_runtime_schema",base,b,false,"wall_s schema");
  // Adjacent integers above double's exact range must not collapse to equality.
  auto integer = [](uint64_t v) {std::vector<std::byte> bytes(sizeof v);std::memcpy(bytes.data(),&v,sizeof v);return umr::make_array("<u8",{},false,std::move(bytes));};
  a=base;b=base;a["frame_start"]=integer(uint64_t(1)<<53);b["frame_start"]=integer((uint64_t(1)<<53)+1);
  check("large_integer_exactness",a,b,false);
  return {{"pass",true},{"count",cases.size()},{"cases",cases}};
}

void write_report(const char* path, const J& report) {
  std::ofstream out(path);
  require(bool(out), "cannot open report " + std::string(path));
  out << report.dump(2) << '\n';
  out.close();
  require(bool(out), "cannot write report " + std::string(path));
}
} // namespace

int main(int argc, char** argv) {
  J tests;
  try {
    require((argc == 2 && std::string(argv[1]) == "--self-test") || argc == 4,
            "usage: --self-test OR CPU.npz CUDA.npz REPORT.json");
    tests = self_test();
    if (argc == 2) {std::cout << tests.dump(2) << '\n';return 0;}
    auto report = compare(load(argv[1]), load(argv[2]));
    report["self_test"] = tests;
    write_report(argv[3],report);
    std::cout << report.dump(2) << '\n';
    return report.at("pass").get<bool>() ? 0 : 1;
  } catch (const std::exception& e) {
    // Replace stale success reports even for schema/finite/load failures.
    if (argc == 4) {
      try {write_report(argv[3],{{"pass",false},{"error",e.what()},{"self_test",tests}});}
      catch (const std::exception& output_error) {std::cerr << output_error.what() << '\n';}
    }
    std::cerr << e.what() << '\n';
    return 1;
  }
}
