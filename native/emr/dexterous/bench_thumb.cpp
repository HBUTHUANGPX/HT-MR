#include "bench_thumb.hpp"
#include "emr/human/numeric.hpp"
#include "bench_thumb_solver.hpp"
#include "bench_thumb_synthetic.hpp"
#include "hand_initialization.hpp"
#include "numpy_profile.hpp"
#include "umr/array.hpp"
#include "umr/npy_header.hpp"
#include "umr/unicode.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <bit>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <set>
#include <sstream>
#include <unistd.h>
#include <unzip.h>

namespace htmr::emr {
namespace {
using J = umr::Value;
using namespace bench_thumb_detail;
constexpr size_t file_limit = 16 * 1024 * 1024;
void require(bool ok, const std::string &message) {
  if (!ok)
    throw std::invalid_argument("thumb map: " + message);
}
const J &field(const J &j, const char *key) {
  auto p = j.find(key);
  require(p != nullptr, std::string("missing ") + key);
  return *p;
}
double number(const J &j) {
  require(j.kind == J::Kind::Integer || j.kind == J::Kind::Float,
          "expected a real number");
  double x = j.kind == J::Kind::Integer ? std::stod(j.text) : j.real;
  require(std::isfinite(x), "nonfinite number");
  return x;
}
void domain(HandThumbMap &map, const J &meta) {
  require(meta.kind == J::Kind::Object, "meta must be an object");
  auto lo = meta.find("x_min"), hi = meta.find("x_max");
  require(bool(lo) == bool(hi), "feature domain needs both x_min and x_max");
  if (!lo)
    return;
  require(lo->kind == J::Kind::Array && hi->kind == J::Kind::Array &&
              lo->items.size() == 12 && hi->items.size() == 12,
          "feature domain shape");
  map.feature_min = Eigen::VectorXd(12);
  map.feature_max = Eigen::VectorXd(12);
  for (int i = 0; i < 12; ++i) {
    (*map.feature_min)[i] = number(lo->items[i]);
    (*map.feature_max)[i] = number(hi->items[i]);
    require((*map.feature_min)[i] <= (*map.feature_max)[i],
            "reversed feature domain");
  }
}
void validate(const HandThumbMap &map, const HandRobotSpec &spec) {
  require(!map.joints.empty() && map.joints == spec.fingers[0].joints,
          "joint_names do not match the robot thumb joint order");
  require(map.A.rows() == int(map.joints.size()) && map.A.cols() == 12 &&
              map.b.size() == map.A.rows() && map.A.allFinite() &&
              map.b.allFinite(),
          "invalid affine shapes or values");
  std::set<std::string> unique(map.joints.begin(), map.joints.end());
  require(unique.size() == map.joints.size(), "duplicate thumb joint");
}
std::string contents(const std::filesystem::path &path) {
  std::ifstream f(path, std::ios::binary);
  require(bool(f), "cannot open " + path.string());
  return {std::istreambuf_iterator<char>(f), {}};
}
// Bound the archive before the shared reader allocates member buffers.
void check_archive(const std::filesystem::path &path) {
  auto z = unzOpen64(path.c_str());
  require(z != nullptr, "invalid NPZ archive");
  try {
    int status = unzGoToFirstFile(z);
    size_t count = 0, total = 0;
    while (status == UNZ_OK) {
      unz_file_info64 i{};
      require(unzGetCurrentFileInfo64(z, &i, nullptr, 0, nullptr, 0, nullptr,
                                      0) == UNZ_OK,
              "invalid NPZ member");
      require(++count <= 64 && i.size_filename <= 256 &&
                  i.uncompressed_size <= file_limit &&
                  i.uncompressed_size <= file_limit - total,
              "NPZ archive exceeds thumb map bounds");
      std::array<char, 257> filename{};
      require(unzGetCurrentFileInfo64(z, &i, filename.data(), filename.size(),
                                      nullptr, 0, nullptr, 0) == UNZ_OK,
              "invalid NPZ member name");
      std::string key(filename.data(), i.size_filename);
      if (key.ends_with(".npy"))
        key.resize(key.size() - 4);
      if (key == "A" || key == "b" || key == "joint_names" || key == "meta") {
        // The general storage reader also supports object arrays. Reject them
        // from the NPY header before it can interpret any pickle payload.
        require(unzOpenCurrentFile(z) == UNZ_OK, "cannot inspect NPY header");
        std::vector<unsigned char> prefix(
            std::min<uint64_t>(i.uncompressed_size, 10012));
        size_t done = 0;
        while (done < prefix.size()) {
          int n =
              unzReadCurrentFile(z, prefix.data() + done, prefix.size() - done);
          if (n <= 0)
            break;
          done += n;
        }
        unzCloseCurrentFile(z);
        require(done == prefix.size() && done >= 10 &&
                    std::memcmp(prefix.data(), "\x93NUMPY", 6) == 0,
                "expected numeric/string NPY members");
        unsigned major = prefix[6];
        size_t start = major == 1 ? 10 : 12, length = 0;
        require(major >= 1 && major <= 3 && prefix[7] == 0 && done >= start,
                "unsupported NPY version");
        for (size_t k = 8; k < start; ++k)
          length |= size_t(prefix[k]) << (8 * (k - 8));
        require(length <= 10000 && start + length <= done,
                "invalid NPY header length");
        auto header = umr::parse_npy_header(std::string(
            reinterpret_cast<const char *>(prefix.data() + start), length));
        require(header.dtype.find('O') == std::string::npos,
                "object/pickle arrays are not accepted");
      }
      total += i.uncompressed_size;
      status = unzGoToNextFile(z);
    }
    require(status == UNZ_END_OF_LIST_OF_FILE, "invalid NPZ directory");
    unzClose(z);
  } catch (...) {
    unzClose(z);
    throw;
  }
}
using Loaded = ThumbMapFit;
Loaded load_file(const HandRobotSpec &spec, std::filesystem::path path) {
  if (!std::filesystem::is_regular_file(path) && path.extension() != ".npz" &&
      path.extension() != ".json")
    path += ".npz";
  require(std::filesystem::is_regular_file(path),
          "file not found: " + path.string());
  require(std::filesystem::file_size(path) <= file_limit,
          "file exceeds 16 MiB");
  Loaded out;
  if (path.extension() == ".json") {
    auto j = umr::parse_json(contents(path));
    const auto &a = field(j, "A"), &b = field(j, "b"),
               &names = field(j, "joint_names");
    require(a.kind == J::Kind::Array && b.kind == J::Kind::Array &&
                names.kind == J::Kind::Array &&
                a.items.size() == spec.fingers[0].joints.size() &&
                b.items.size() == a.items.size() &&
                names.items.size() == a.items.size(),
            "invalid JSON affine shapes");
    for (const auto &row : a.items) {
      require(row.kind == J::Kind::Array && row.items.size() == 12,
              "A needs twelve features");
      for (const auto &v : row.items)
        number(v);
    }
    for (const auto &v : b.items)
      number(v);
    for (const auto &v : names.items)
      require(v.kind == J::Kind::String, "joint name must be a string");
    if (auto meta = j.find("meta"))
      out.meta = *meta;
    // Reuse established JSON loading after checking its permissive parsing.
    out.map = load_hand_thumb_map(path);
  } else {
    check_archive(path);
    auto arrays =
        umr::load_cache_fields(path, {"A", "b", "joint_names", "meta"});
    auto get = [&](const std::string &key) -> umr::Array {
      for (auto &[k, v] : arrays)
        if (k == key)
          return umr::contiguous_array(v);
      throw std::invalid_argument("thumb map: missing NPZ field " + key);
    };
    auto a = get("A"), b = get("b"), names = get("joint_names");
    size_t n = spec.fingers[0].joints.size();
    require(a.shape == std::vector<size_t>{n, 12} &&
                b.shape == std::vector<size_t>{n} &&
                names.shape == std::vector<size_t>{n},
            "invalid NPZ affine shapes");
    out.map.A.resize(n, 12);
    out.map.b.resize(n);
    for (size_t i = 0; i < n; ++i) {
      for (int k = 0; k < 12; ++k)
        out.map.A(i, k) =
            detail::numeric_value(a, a.fortran ? i + n * k : i * 12 + k);
      out.map.b[i] = detail::numeric_value(b, i);
      auto one = names;
      one.shape = {};
      one.strides = {};
      one.nbytes = one.itemsize;
      one.data = names.data + i * names.itemsize;
      out.map.joints.push_back(umr::unicode_scalar_text(one));
    }
    for (auto &[k, v] : arrays)
      if (k == "meta") {
        require(v.shape.empty(), "meta must be a scalar JSON string");
        out.meta = umr::parse_json(umr::unicode_scalar_text(v));
      }
  }
  domain(out.map, out.meta);
  validate(out.map, spec);
  return out;
}
J vector_json(const Eigen::VectorXd &v) {
  J a = J::array();
  for (int i = 0; i < v.size(); ++i)
    a.items.push_back(J::floating(v[i]));
  return a;
}
umr::Array array(const Eigen::MatrixXd &a, bool vector = false) {
  std::vector<std::byte> bytes(a.size() * 8);
  for (int i = 0; i < a.rows(); ++i)
    for (int k = 0; k < a.cols(); ++k) {
      double v = a(i, k);
      auto p = reinterpret_cast<const std::byte *>(&v);
      std::copy(p, p + 8, bytes.begin() + (i * a.cols() + k) * 8);
    }
  return umr::make_array(
      std::endian::native == std::endian::little ? "<f8" : ">f8",
      vector ? std::vector<size_t>{size_t(a.rows())}
             : std::vector<size_t>{size_t(a.rows()), size_t(a.cols())},
      false, std::move(bytes));
}
// This is intentionally a native version key, not the Python source hash.
// FNV-1a checks all geometry inputs/mesh contents; it is not a security hash.
std::string cache_key(const HandRobotSpec &spec, double ridge = 1e-6) {
  uint64_t hash = 14695981039346656037ULL;
  auto add = [&](const std::string &s) {
    for (unsigned char c : s) {
      hash ^= c;
      hash *= 1099511628211ULL;
    }
    hash ^= 255;
    hash *= 1099511628211ULL;
  };
  add("native-synthetic-thumb-v2;episodes=4x5x90;sweeps=8x90;share=.05;ridge="
      "1e-6;trf=200;restarts=8");
  add(spec.name);
  add(spec.side);
  add(spec.palm_link);
  add(contents(spec.urdf));
  std::ostringstream text;
  text << std::setprecision(17) << spec.flexion_sign << ',' << ridge;
  for (const auto &f : spec.fingers) {
    for (const auto &s : f.segments)
      add(s);
    add(f.tip);
    for (const auto &s : f.joints)
      add(s);
    for (const auto &s : f.flexion)
      add(s);
    for (const auto &s : f.abduction)
      add(s);
  }
  for (const auto &s : spec.palm_keypoints)
    add(s);
  for (const auto &[k, v] : spec.components) {
    add(k);
    for (const auto &s : v)
      add(s);
  }
  for (const auto &[k, v] : spec.semantic) {
    add(k);
    add(v);
  }
  for (const auto *group :
       {&spec.palm_group, &spec.capsule_segments, &spec.palm_test_segments,
        &spec.palm_test_exclude}) {
    add(std::to_string(group->size()));
    for (const auto &name : *group)
      add(name);
  }
  add(std::to_string(spec.palm_hull_max_planes));
  const auto &p = spec.parameters;
  text << ',' << p.pad_spacing << ',' << p.surface_spacing << ','
       << p.palmar_cos << ',' << p.apex_distal_fraction << ','
       << p.apex_plateau_tol << ',' << p.belly_radius << ','
       << p.centerline_band << ',' << p.capsule_radius_percentile << ','
       << p.max_pad_samples << ',' << p.centerline_nodes << ',' << p.seed;
  add(text.str());
  boost::property_tree::ptree doc;
  boost::property_tree::read_xml(spec.urdf.string(), doc);
  for (const auto &[tag, node] : doc.get_child("robot"))
    if (tag == "link")
      for (const auto &[kind, n] : node)
        if (kind == "collision" || kind == "visual")
          if (auto mesh = n.get_child_optional("geometry.mesh")) {
            std::string name = mesh->get<std::string>("<xmlattr>.filename");
            if (name.starts_with("package://")) {
              name = name.substr(10);
              auto slash = name.find('/');
              require(slash != std::string::npos, "bad mesh URI");
              name = name.substr(slash + 1);
            }
            add(contents(spec.urdf.parent_path() / name));
          }
  std::ostringstream key;
  key << "native-v2-" << std::hex << std::setw(16) << std::setfill('0') << hash;
  return key.str();
}
J strings(const std::vector<std::string> &values) {
  J out = J::array();
  for (const auto &v : values)
    out.items.push_back(J::string(v));
  return out;
}
J errors(const HandThumbMap &map, const Eigen::MatrixXd &x,
         const Eigen::MatrixXd &theta, const Eigen::VectorXd &lo,
         const Eigen::VectorXd &hi, bool clip = true) {
  Eigen::MatrixXd pred = hand_numpy::matmul(x, map.A.transpose());
  pred.rowwise() += map.b.transpose();
  std::vector<double> all, frames;
  for (int t = 0; t < x.rows(); ++t) {
    double largest = 0;
    for (int k = 0; k < theta.cols(); ++k) {
      double p = clip ? std::clamp(pred(t, k), lo[k], hi[k]) : pred(t, k);
      double e = std::abs(p - theta(t, k)) * 180 / std::acos(-1.);
      all.push_back(e);
      largest = std::max(largest, e);
    }
    frames.push_back(largest);
  }
  auto mean = [](const auto &v) {
    return std::accumulate(v.begin(), v.end(), 0.) / v.size();
  };
  auto quantile = [](std::vector<double> v, double q) {
    std::sort(v.begin(), v.end());
    double i = q * (v.size() - 1);
    size_t a = size_t(i), b = std::min(a + 1, v.size() - 1);
    return v[a] + (v[b] - v[a]) * (i - a);
  };
  J out = J::object();
  out.set("mean", J::floating(mean(all)));
  out.set("median", J::floating(quantile(all, .5)));
  out.set("p95", J::floating(quantile(all, .95)));
  out.set("max", J::floating(*std::max_element(all.begin(), all.end())));
  out.set("frame_max_mean", J::floating(mean(frames)));
  out.set("frame_max_p95", J::floating(quantile(frames, .95)));
  return out;
}
J weight_meta() {
  J a = J::array();
  for (double v : {.5, .7, 1., 1.})
    a.items.push_back(J::floating(v));
  return a;
}
void merge(J &dst, const J &src) {
  require(src.kind == J::Kind::Object, "meta must be an object");
  for (const auto &[k, v] : src.entries)
    dst.set(k, v);
}
} // namespace
std::vector<int> thumb_sample_indices(int frames, int count) {
  require(frames > 0 && count > 0, "frame counts must be positive");
  count = std::min(frames, count);
  std::vector<int> out;
  for (int i = 0; i < count; ++i) {
    double x = count == 1 ? 0 : double(i) * (double(frames - 1) / (count - 1));
    double floor = std::floor(x), fraction = x - floor;
    int n = int(floor);
    if (fraction > .5 || (fraction == .5 && (n % 2)))
      ++n;
    if (out.empty() || out.back() != n)
      out.push_back(n);
  }
  return out;
}
ThumbMapFit fit_thumb_map(const HandRobotSpec &spec, const Eigen::MatrixXd &x,
                          const Eigen::MatrixXd &theta,
                          const Eigen::VectorXd &lo, const Eigen::VectorXd &hi,
                          double ridge, const J &meta,
                          const Eigen::VectorXd &sample_weight) {
  require(x.rows() > 0 && x.cols() == 12 && theta.rows() == x.rows() &&
              theta.cols() == int(spec.fingers[0].joints.size()),
          "training shapes");
  require(x.allFinite() && theta.allFinite() && std::isfinite(ridge) &&
              ridge >= 0,
          "invalid training values/ridge");
  require(lo.size() == theta.cols() && hi.size() == theta.cols() &&
              lo.allFinite() && hi.allFinite() &&
              (lo.array() <= hi.array()).all(),
          "invalid joint limits");
  Eigen::VectorXd w = sample_weight.size()
                          ? sample_weight
                          : Eigen::VectorXd::Constant(x.rows(), 1. / x.rows());
  require(w.size() == x.rows() && w.allFinite() && (w.array() >= 0).all() &&
              std::isfinite(w.sum()) && w.sum() > 0,
          "invalid sample weights");
  w /= w.sum();
  Eigen::RowVectorXd mx = hand_numpy::matmul(w.transpose(), x),
                     mt = hand_numpy::matmul(w.transpose(), theta);
  Eigen::MatrixXd xc = x.rowwise() - mx, tc = theta.rowwise() - mt;
  Eigen::MatrixXd weighted = xc.array().colwise() * w.array();
  Eigen::MatrixXd gram = hand_numpy::matmul(weighted.transpose(), xc);
  gram.diagonal().array() += ridge;
  Eigen::MatrixXd rhs = hand_numpy::matmul(weighted.transpose(), tc);
  ThumbMapFit out;
  out.map.joints = spec.fingers[0].joints;
  out.map.A.resize(theta.cols(), 12);
  for (int k = 0; k < theta.cols(); ++k)
    out.map.A.row(k) = hand_numpy::least_squares(gram, rhs.col(k)).transpose();
  out.map.b = mt.transpose() - hand_numpy::matmul(out.map.A, mx.transpose());
  out.map.feature_min = x.colwise().minCoeff().transpose();
  out.map.feature_max = x.colwise().maxCoeff().transpose();
  out.meta.set("robot", J::string(spec.name));
  out.meta.set("ridge", J::floating(ridge));
  out.meta.set("num_frames", J::integer(std::to_string(x.rows())));
  out.meta.set("x_min", vector_json(*out.map.feature_min));
  out.meta.set("x_max", vector_json(*out.map.feature_max));
  out.meta.set("theta_min",
               vector_json(theta.colwise().minCoeff().transpose()));
  out.meta.set("theta_max",
               vector_json(theta.colwise().maxCoeff().transpose()));
  merge(out.meta, meta);
  if (!out.meta.find("train_error_deg"))
    out.meta.set("train_error_deg", errors(out.map, x, theta, lo, hi));
  validate(out.map, spec);
  return out;
}
ThumbMapFit
fit_thumb_map_on_hands(const HandRobotSpec &spec,
                       const std::vector<NativeHumanHandInput> &hands,
                       const std::vector<std::string> &ids, int count,
                       int heldout, double ridge, const J &meta) {
  require(!hands.empty() && hands.size() == ids.size(),
          "one clip id per hand required");
  auto start = std::chrono::steady_clock::now();
  auto geometry = derive_hand_production_geometry(spec);
  DexterousHandModel model(geometry.solver, spec.urdf.string());
  geometry.rest_palm = hand_initializer_float_palm(geometry, model);
  ThumbChain chain(spec, geometry);
  std::vector<Eigen::MatrixXd> xs, ts;
  std::vector<int> clips;
  int rows = 0;
  for (size_t c = 0; c < hands.size(); ++c) {
    const auto &raw = hands[c];
    auto idx = thumb_sample_indices(raw.motion.num_frames(), count);
    auto m = raw.motion;
    auto surf = raw.surface;
    m.positions.clear();
    m.rotations.clear();
    surf.vertices.clear();
    surf.normals.clear();
    size_t n = raw.motion.joint_names.size();
    for (int t : idx) {
      m.positions.insert(m.positions.end(),
                         raw.motion.positions.begin() + t * n,
                         raw.motion.positions.begin() + (t + 1) * n);
      if (!raw.motion.rotations.empty())
        m.rotations.insert(m.rotations.end(),
                           raw.motion.rotations.begin() + t * n,
                           raw.motion.rotations.begin() + (t + 1) * n);
      surf.vertices.push_back(raw.surface.vertices.at(t));
      if (!raw.surface.normals.empty())
        surf.normals.push_back(raw.surface.normals.at(t));
    }
    auto h = prepare_human_hand(m, std::move(surf), raw.mapping, "right");
    Eigen::MatrixXd x(idx.size(), 12);
    for (size_t t = 0; t < idx.size(); ++t) {
      const auto &f = h.frames[t];
      Eigen::Matrix3d R =
          hand_numpy::matmul3(f.palm, geometry.rest_palm.transpose());
      for (int k = 0; k < 4; ++k) {
        Eigen::Vector3d v = k < 3 ? f.bones[k + 1] : f.pad_normal[0];
        for (int j = 0; j < 3; ++j)
          x(t, 3 * k + j) = (R(0, j) * v[0] + R(1, j) * v[1]) + R(2, j) * v[2];
      }
    }
    xs.push_back(x);
    ts.push_back(solve_clip(chain, x));
    rows += x.rows();
    clips.insert(clips.end(), x.rows(), c);
  }
  Eigen::MatrixXd x(rows, 12), theta(rows, chain.lower.size());
  int at = 0;
  for (size_t i = 0; i < xs.size(); ++i) {
    x.middleRows(at, xs[i].rows()) = xs[i];
    theta.middleRows(at, xs[i].rows()) = ts[i];
    at += xs[i].rows();
  }
  J info = J::object();
  info.set("source", J::string("human_clips"));
  info.set("train_clips", strings(ids));
  info.set("frames_per_clip", J::integer(std::to_string(count)));
  info.set("weights", weight_meta());
  merge(info, meta);
  if (heldout > 0 && heldout < int(hands.size())) {
    auto selected = thumb_sample_indices(hands.size(), heldout);
    std::set<int> held(selected.begin(), selected.end());
    int nh = std::count_if(clips.begin(), clips.end(),
                           [&](int c) { return held.contains(c); });
    Eigen::MatrixXd xt(rows - nh, 12), tt(rows - nh, theta.cols()), xh(nh, 12),
        th(nh, theta.cols());
    int a = 0, b = 0;
    for (int i = 0; i < rows; ++i)
      if (held.contains(clips[i])) {
        xh.row(b) = x.row(i);
        th.row(b++) = theta.row(i);
      } else {
        xt.row(a) = x.row(i);
        tt.row(a++) = theta.row(i);
      }
    auto cv = fit_thumb_map(spec, xt, tt, chain.lower, chain.upper, ridge);
    std::vector<std::string> names;
    for (int i : selected)
      names.push_back(ids[i]);
    info.set("heldout_clips", strings(names));
    info.set("heldout_frames", J::integer(std::to_string(nh)));
    info.set("heldout_error_deg",
             errors(cv.map, xh, th, chain.lower, chain.upper));
  }
  auto out =
      fit_thumb_map(spec, x, theta, chain.lower, chain.upper, ridge, info);
  out.meta.set("fit_seconds",
               J::floating(std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - start)
                               .count()));
  return out;
}
Eigen::MatrixXd solve_thumb_targets(const HandRobotSpec &spec,
                                    const Eigen::MatrixXd &features) {
  require(features.cols() == 12 && features.rows() > 0 && features.allFinite(),
          "invalid thumb features");
  auto geometry = derive_hand_production_geometry(spec);
  ThumbChain chain(spec, geometry);
  return solve_clip(chain, features);
}
ThumbMapFit fit_default_thumb_map(const HandRobotSpec &spec, double ridge) {
  require(spec.side == "right", "synthetic fitting requires the right hand");
  auto start = std::chrono::steady_clock::now();
  auto geometry = derive_hand_production_geometry(spec);
  DexterousHandModel model(geometry.solver, spec.urdf.string());
  geometry.rest_palm = hand_initializer_float_palm(geometry, model);
  ThumbChain chain(spec, geometry);
  const std::vector<std::string> presets{"power_cylinder", "tripod_sphere",
                                         "lateral_pinch_box", "palm_press_box"};
  auto data = [&](bool sweep, int first, int last,
                  std::vector<std::string> &ids) {
    int n = (last - first) * (sweep ? 1 : 4) * 90;
    Eigen::MatrixXd x(n, 12), theta(n, chain.lower.size());
    int row = 0;
    for (int p = 0; p < (sweep ? 1 : 4); ++p)
      for (int seed = first; seed < last; ++seed) {
        Eigen::MatrixXd f =
            sweep ? synthetic_sweep_features(seed, geometry.rest_palm)
                  : synthetic_episode_features(p, seed, geometry.rest_palm);
        x.middleRows(row, 90) = f;
        theta.middleRows(row, 90) = solve_clip(chain, f);
        row += 90;
        ids.push_back((sweep ? "sweep" : presets[p]) + "/" +
                      std::to_string(seed));
      }
    return std::pair{x, theta};
  };
  std::vector<std::string> ids;
  auto [xe, te] = data(false, 0, 5, ids);
  auto [xs, ts] = data(true, 0, 8, ids);
  Eigen::MatrixXd x(xe.rows() + xs.rows(), 12),
      theta(x.rows(), chain.lower.size());
  x << xe, xs;
  theta << te, ts;
  Eigen::VectorXd w(x.rows());
  w.head(xe.rows()).setConstant(.95 / xe.rows());
  w.tail(xs.rows()).setConstant(.05 / xs.rows());
  J meta = J::object();
  meta.set("source", J::string("extreme_motion_retargeting.human.synthetic"));
  meta.set("presets", strings(presets));
  auto seeds = [](int a, int b) {
    J j = J::array();
    for (int i = a; i < b; ++i)
      j.items.push_back(J::integer(std::to_string(i)));
    return j;
  };
  meta.set("train_seeds", seeds(0, 5));
  meta.set("heldout_seeds", seeds(5, 7));
  meta.set("sweep_seeds", seeds(0, 8));
  meta.set("heldout_sweep_seeds", seeds(100, 104));
  meta.set("sweep_share", J::floating(.05));
  meta.set("train_clips", strings(ids));
  meta.set("weights", weight_meta());
  meta.set("cache_key", J::string(cache_key(spec, ridge)));
  auto out =
      fit_thumb_map(spec, x, theta, chain.lower, chain.upper, ridge, meta, w);
  ids.clear();
  auto [xh, th] = data(false, 5, 7, ids);
  out.meta.set("heldout_clips", strings(ids));
  out.meta.set("heldout_frames", J::integer(std::to_string(xh.rows())));
  out.meta.set("heldout_error_deg",
               errors(out.map, xh, th, chain.lower, chain.upper));
  out.meta.set("heldout_error_raw_deg",
               errors(out.map, xh, th, chain.lower, chain.upper, false));
  ids.clear();
  auto [sw, st] = data(true, 100, 104, ids);
  out.meta.set("heldout_sweep_clips", strings(ids));
  out.meta.set("heldout_sweep_error_deg",
               errors(out.map, sw, st, chain.lower, chain.upper));
  out.meta.set("fit_seconds",
               J::floating(std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - start)
                               .count()));
  return out;
}
std::filesystem::path save_thumb_map(const ThumbMapFit &fitted,
                                     std::filesystem::path path) {
  if (path.extension() != ".json" && path.extension() != ".npz")
    path += ".npz";
  if (path.extension() == ".npz") {
    umr::publish_result_npz(
        path,
        {{"A", array(fitted.map.A)},
         {"b", array(fitted.map.b, true)},
         {"joint_names", umr::unicode_strings(fitted.map.joints)},
         {"meta", umr::unicode_scalar(fitted.meta.json())}},
        false);
    return path;
  }
  J root = J::object(), a = J::array();
  for (int i = 0; i < fitted.map.A.rows(); ++i)
    a.items.push_back(vector_json(fitted.map.A.row(i).transpose()));
  root.set("A", a);
  root.set("b", vector_json(fitted.map.b));
  root.set("joint_names", strings(fitted.map.joints));
  root.set("meta", fitted.meta);
  if (!path.parent_path().empty())
    std::filesystem::create_directories(path.parent_path());
  std::string pattern = path.string() + ".tmp.XXXXXX";
  std::vector<char> tmp(pattern.begin(), pattern.end());
  tmp.push_back(0);
  int fd = mkstemp(tmp.data());
  require(fd >= 0, "cannot create output temporary file");
  close(fd);
  try {
    std::ofstream f(tmp.data());
    f << root.json() << '\n';
    f.close();
    require(bool(f), "cannot write output");
    std::filesystem::rename(tmp.data(), path);
  } catch (...) {
    std::filesystem::remove(tmp.data());
    throw;
  }
  return path;
}

HandThumbMap load_bench_thumb_map(const HandRobotSpec &spec,
                                  const std::filesystem::path &path,
                                  const std::filesystem::path &cache_root) {
  if (path.string() != "synthetic")
    return load_file(spec, path).map;
  require(spec.name == "sharpa_wave" || spec.name == "unitree_dex5",
          "synthetic fitting supports sharpa_wave and unitree_dex5");
  require(spec.side == "right", "synthetic fitting requires the right-hand "
                                "spec (mirror the fitted hand afterward)");
  std::string key = cache_key(spec);
  auto cache = cache_root / "thumb_maps" / ("thumb_map_" + spec.name + ".npz");
  if (!cache_root.empty() && std::filesystem::is_regular_file(cache)) {
    try {
      auto old = load_file(spec, cache);
      auto k = old.meta.find("cache_key");
      if (k && k->kind == J::Kind::String && k->text == key)
        return old.map;
    } catch (const std::exception &) {
    } // Corrupt/stale caches are rebuilt.
  }
  auto fitted = fit_default_thumb_map(spec);
  fitted.meta.set("cache_key", J::string(key));
  if (!cache_root.empty()) {
    umr::Cache arrays{{"A", array(fitted.map.A)},
                      {"b", array(fitted.map.b, true)},
                      {"joint_names", umr::unicode_strings(fitted.map.joints)},
                      {"meta", umr::unicode_scalar(fitted.meta.json())}};
    // The storage layer publishes by atomic rename from a unique sibling file.
    umr::publish_result_npz(cache, arrays, false);
  }
  return fitted.map;
}
} // namespace htmr::emr
