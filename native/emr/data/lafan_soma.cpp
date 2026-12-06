// Native counterpart of scripts/data/locomotion/lafan1_to_soma.py.
#include "lafan_soma.hpp"
#include "bvh_io.hpp"
#include "roots.hpp"
#include "soma_bvh.hpp"
#include "soma_conversion.hpp"
#include "umr/numerics.hpp"
#include "umr/smplx.hpp" // Shared tensor-to-NPY array adapter; no SMPL model is used.
#include "umr/unicode.hpp"
#include <ATen/ATen.h>
#include <ATen/Parallel.h>
#include <ATen/core/grad_mode.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace htmr::emr::data {
namespace fs = std::filesystem;
using Json = nlohmann::ordered_json;

const std::map<std::string, Eigen::Matrix3d> &lafan_soma_pre() {
  static const auto pre = [] {
    std::map<std::string, Eigen::Matrix3d> result;
    Eigen::Matrix3d trunk, leg, foot, left_arm, right_arm;
    trunk << 0, 1, 0, 0, 0, 1, 1, 0, 0;
    leg << 0, -1, 0, 0, 0, 1, -1, 0, 0;
    foot << 0, 0, 1, 0, 1, 0, -1, 0, 0;
    left_arm << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    right_arm << -1, 0, 0, 0, 0, -1, 0, -1, 0;
    for (const auto *name : {"Hips", "Spine", "Spine1", "Spine2", "Neck", "Head"})
      result.emplace(name, trunk);
    for (const auto *side : {"Left", "Right"}) {
      const std::string s = side;
      for (const auto *name : {"UpLeg", "Leg"})
        result.emplace(s + name, leg);
      result.emplace(s + "Toe", foot);
      result.emplace(s + "Foot", foot * Eigen::AngleAxisd(
          -20.0 * std::numbers::pi / 180., Eigen::Vector3d::UnitX()).toRotationMatrix());
      for (const auto *name : {"Shoulder", "Arm", "ForeArm", "Hand"})
        result.emplace(s + name, s == "Left" ? left_arm : right_arm);
    }
    return result;
  }();
  return pre;
}

std::map<std::string, Eigen::Vector3d>
lafan_soma_virtual_rest(const fs::path &path) {
  auto b = parse_bvh(path);
  std::vector<Eigen::Vector3d> positions(b.names.size(), Eigen::Vector3d::Zero());
  std::map<std::string, Eigen::Vector3d> result;
  for (size_t j = 0; j < b.names.size(); ++j) {
    int p = b.parents[j];
    if (p >= 0) {
      if (size_t(p) >= j)
        throw std::invalid_argument("LAFAN1 BVH parents must precede children");
      positions[j] = positions[p] + lafan_soma_pre().at(b.names[p]).transpose() *
          (b.offsets[j] * CM_TO_M);
    }
    result.emplace(b.names[j], positions[j]);
  }
  return result;
}

namespace {
constexpr int fps = 30, fit_clips = 4, fit_stride = 90;
constexpr int64_t batch_size = 1024;
constexpr double toe_cap = std::numbers::pi / 3., toe_ahead = .01;
using Pair = std::pair<std::string, std::string>;
const std::vector<Pair> position_pairs = {
    {"LeftLeg", "LeftUpLeg"}, {"RightLeg", "RightUpLeg"},
    {"LeftShin", "LeftLeg"}, {"RightShin", "RightLeg"},
    {"LeftFoot", "LeftFoot"}, {"RightFoot", "RightFoot"},
    {"LeftToeBase", "LeftToe"}, {"RightToeBase", "RightToe"},
    {"Neck1", "Neck"}, {"Head", "Head"},
    {"LeftArm", "LeftArm"}, {"RightArm", "RightArm"},
    {"LeftForeArm", "LeftForeArm"}, {"RightForeArm", "RightForeArm"},
    {"LeftHand", "LeftHand"}, {"RightHand", "RightHand"}};

struct Options {
  fs::path raw, out, assets;
  std::vector<std::string> clips;
  std::string root_fit = "legs", foot_offset = "flat";
  bool no_bvh = false, toe_lift = true, fit_trunk = true, check_bvh = false, help = false;
  int shard_index = 0, shard_count = 1;
};

Options parse_options(int argc, char **argv, const Roots &r) {
  Options o;
  o.raw = r.raw / "lafan1";
  o.out = r.datasets / "lafan1_soma";
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], value;
    auto eq = key.find('=');
    const bool assigned = eq != std::string::npos;
    if (assigned) { value = key.substr(eq + 1); key.resize(eq); }
    if (key == "--help" || key == "-h") {
      if (assigned) throw std::invalid_argument(key + " does not take a value");
      o.help = true;
      return o;
    }
    if (key == "--clips") {
      o.clips.clear();
      if (assigned) o.clips.push_back(value);
      else while (i + 1 < argc && !std::string(argv[i + 1]).starts_with("-"))
        o.clips.emplace_back(argv[++i]);
      continue;
    }
    bool *flag = nullptr;
    bool flag_value = true;
    if (key == "--no-bvh") flag = &o.no_bvh;
    else if (key == "--check-bvh") flag = &o.check_bvh;
    else if (key == "--toe-lift" || key == "--no-toe-lift") {
      flag = &o.toe_lift; flag_value = key == "--toe-lift";
    } else if (key == "--fit-trunk" || key == "--no-fit-trunk") {
      flag = &o.fit_trunk; flag_value = key == "--fit-trunk";
    }
    if (flag) {
      if (assigned) throw std::invalid_argument(key + " does not take a value");
      *flag = flag_value;
      continue;
    }
    if (key != "--raw-dir" && key != "--out-dir" && key != "--root-fit" &&
        key != "--foot-offset" && key != "--shard" && key != "--soma-assets")
      throw std::invalid_argument("unrecognized argument: " + key);
    if (!assigned) {
      if (i + 1 == argc || std::string(argv[i + 1]).starts_with("-"))
        throw std::invalid_argument("expected value for " + key);
      value = argv[++i];
    }
    if (key == "--raw-dir") o.raw = value;
    else if (key == "--out-dir") o.out = value;
    else if (key == "--soma-assets") o.assets = value;
    else if (key == "--root-fit") {
      if (value != "legs" && value != "all")
        throw std::invalid_argument("--root-fit must be legs or all");
      o.root_fit = value;
    } else if (key == "--foot-offset") {
      if (value != "bone" && value != "flat")
        throw std::invalid_argument("--foot-offset must be bone or flat");
      o.foot_offset = value;
    }
    else {
      auto slash = value.find('/');
      if (slash == std::string::npos || value.find('/', slash + 1) != std::string::npos)
        throw std::invalid_argument("--shard must be i/n with 0 <= i < n");
      auto integer = [](const std::string &s) {
        size_t used = 0;
        int result = std::stoi(s, &used);
        if (used != s.size()) throw std::invalid_argument("invalid shard integer");
        return result;
      };
      o.shard_index = integer(value.substr(0, slash));
      o.shard_count = integer(value.substr(slash + 1));
      if (o.shard_count <= 0 || o.shard_index < 0 || o.shard_index >= o.shard_count)
        throw std::invalid_argument("--shard must be i/n with 0 <= i < n");
    }
  }
  if (o.root_fit != "legs" && o.root_fit != "all")
    throw std::invalid_argument("--root-fit must be legs or all");
  if (o.foot_offset != "bone" && o.foot_offset != "flat")
    throw std::invalid_argument("--foot-offset must be bone or flat");
  return o;
}

double rounded(double x, int digits) {
  // Python round rounds the binary float itself, not a rounded x * 10**digits.
  std::stringstream text;
  text.imbue(std::locale::classic());
  text << std::fixed << std::setprecision(digits) << x;
  double result = 0;
  text >> result;
  return result;
}
double percentile(std::vector<double> values, double q) {
  if (values.empty()) throw std::invalid_argument("percentile of empty motion");
  std::sort(values.begin(), values.end());
  const double f = (values.size() - 1) * q / 100.;
  const size_t lo = size_t(std::floor(f)), hi = size_t(std::ceil(f));
  const double fraction = f - lo, difference = values[hi] - values[lo];
  // NumPy's linear percentile uses the upper endpoint for fraction >= .5.
  return fraction >= .5 ? values[hi] - difference * (1. - fraction)
                        : values[lo] + difference * fraction;
}
void write_text(const fs::path &path, const std::string &text) {
  std::ofstream out(path, std::ios::binary);
  if (!out || !(out << text)) throw std::runtime_error("cannot write " + path.string());
  out.close();
  if (!out) throw std::runtime_error("cannot finish writing " + path.string());
}
std::string converter_json(const Json &value) {
  // Match Python json.dumps(sort_keys=True), including separator whitespace.
  const auto compact = nlohmann::json(value).dump();
  std::string result;
  bool quoted = false, escaped = false;
  for (char ch : compact) {
    result += ch;
    if (escaped) { escaped = false; continue; }
    if (quoted && ch == '\\') { escaped = true; continue; }
    if (ch == '"') quoted = !quoted;
    if (!quoted && (ch == ',' || ch == ':')) result += ' ';
  }
  return result;
}
std::vector<fs::path> bvh_paths(const fs::path &directory) {
  std::vector<fs::path> paths;
  if (fs::exists(directory))
    for (const auto &e : fs::directory_iterator(directory))
      if (e.is_regular_file() && e.path().extension() == ".bvh") paths.push_back(e.path());
  std::sort(paths.begin(), paths.end());
  return paths;
}

SomaConversionRig lafan_rig() {
  SomaConversionRig rig;
  rig.rot_source = {{"Hips", "Hips"}, {"Spine1", "Spine"},
                    {"Spine2", "Spine1"}, {"Chest", "Spine2"},
                    {"Neck1", "Neck"}, {"Head", "Head"}};
  rig.bone_child = {{"Spine1", {"Spine2", "Spine1"}},
                    {"Spine2", {"Chest", "Spine2"}},
                    {"Chest", {"Neck1", "Neck"}}, {"Neck1", {"Head", "Head"}}};
  for (const std::string side : {"Left", "Right"}) {
    for (const auto *name : {"Shoulder", "Arm", "ForeArm", "Hand", "Foot"})
      rig.rot_source[side + name] = side + name;
    rig.rot_source[side + "Leg"] = side + "UpLeg";
    rig.rot_source[side + "Shin"] = side + "Leg";
    rig.rot_source[side + "ToeBase"] = side + "Toe";
    rig.bone_child[side + "Shoulder"] = {side + "Arm", side + "Arm"};
    rig.bone_child[side + "Arm"] = {side + "ForeArm", side + "ForeArm"};
    rig.bone_child[side + "ForeArm"] = {side + "Hand", side + "Hand"};
    rig.bone_child[side + "Leg"] = {side + "Shin", side + "Leg"};
    rig.bone_child[side + "Shin"] = {side + "Foot", side + "Foot"};
    rig.bone_child[side + "Foot"] = {side + "ToeBase", side + "Toe"};
    rig.scaled[side + "Shin"] = {side + "Leg", side + "UpLeg", side + "Leg"};
    rig.scaled[side + "Foot"] = {side + "Shin", side + "Leg", side + "Foot"};
    rig.scaled[side + "ForeArm"] = {side + "Arm", side + "Arm", side + "ForeArm"};
    rig.scaled[side + "Hand"] = {side + "ForeArm", side + "ForeArm", side + "Hand"};
  }
  rig.pre = lafan_soma_pre();
  return rig;
}

at::Tensor global_rotations(const at::Tensor &local, const std::vector<int64_t> &parents) {
  auto global = at::empty_like(local);
  for (size_t j = 0; j < parents.size(); ++j) {
    const auto p = parents[j];
    if (p < 0) global.select(1, j).copy_(local.select(1, j));
    else global.select(1, j).copy_(at::matmul(global.select(1, p), local.select(1, j)));
  }
  return global;
}

using Matrix3r = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
std::array<std::vector<int64_t>, 2> toe_vertices(const SomaConversionBody &body) {
  auto rest = body.pose(at::eye(3, at::kDouble).reshape({1, 1, 3, 3})
                           .repeat({1, int64_t(body.names.size()), 1, 1}),
                       at::zeros({1, 3}, at::kDouble));
  auto joints = rest.joints.to(at::kDouble).contiguous();
  auto vertices = rest.vertices.to(at::kDouble).contiguous();
  const double *jp = joints.data_ptr<double>(), *vp = vertices.data_ptr<double>();
  std::array<std::vector<int64_t>, 2> result;
  const std::array<int64_t, 2> base = {body.idx("LeftToeBase"), body.idx("RightToeBase")};
  const std::array<int64_t, 2> end = {body.idx("LeftToeEnd"), body.idx("RightToeEnd")};
  for (int64_t v = 0; v < vertices.size(1); ++v) {
    Eigen::Map<const Eigen::Vector3d> point(vp + 3 * v);
    int64_t nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (int64_t j = 0; j < joints.size(1); ++j) {
      const Eigen::Vector3d delta = point - Eigen::Map<const Eigen::Vector3d>(jp + 3 * j);
      const double distance = (delta.x() * delta.x() + delta.y() * delta.y()) + delta.z() * delta.z();
      if (distance < best) { best = distance; nearest = j; }
    }
    for (int side = 0; side < 2; ++side)
      if ((nearest == base[side] || nearest == end[side]) &&
          point.z() - jp[3 * base[side] + 2] >= toe_ahead)
        result[side].push_back(v);
  }
  for (const auto &indices : result)
    if (indices.empty()) throw std::runtime_error("SOMA rest mesh has no toe vertices to lift");
  return result;
}

// Both sides use the same unmodified mesh and global frames, as in the reference.
std::pair<at::Tensor, at::Tensor> lift_toes(const SomaConversionBody &body,
                                         const at::Tensor &input, const at::Tensor &transl) {
  auto local = input.to(at::kDouble).clone().contiguous();
  const auto tv = toe_vertices(body);
  auto angles = at::zeros({local.size(0), 2}, at::kDouble);
  const int64_t nj = local.size(1);
  for (int64_t s = 0; s < local.size(0); s += batch_size) {
    const int64_t e = std::min(s + batch_size, local.size(0));
    auto output = body.pose(local.slice(0, s, e), transl.slice(0, s, e));
    auto joints = output.joints.to(at::kDouble).contiguous();
    auto vertices = output.vertices.to(at::kDouble).contiguous();
    auto global = global_rotations(local.slice(0, s, e), body.parents).contiguous();
    const double *jp = joints.data_ptr<double>(), *vp = vertices.data_ptr<double>(),
                 *gp = global.data_ptr<double>();
    const int64_t nv = vertices.size(1);
    for (int side = 0; side < 2; ++side) {
      const std::string name = side == 0 ? "Left" : "Right";
      const auto ti = body.idx(name + "ToeBase"), fi = body.idx(name + "Foot");
      for (int64_t t = 0; t < e - s; ++t) {
        Eigen::Map<const Matrix3r> toe_global(gp + (t * nj + ti) * 9);
        Eigen::Map<const Matrix3r> foot_global(gp + (t * nj + fi) * 9);
        Eigen::Map<const Eigen::Vector3d> joint(jp + (t * nj + ti) * 3);
        const Eigen::Vector3d axis = -toe_global.col(0);
        double theta = 0;
        for (auto vertex : tv[side]) {
          const Eigen::Vector3d r = Eigen::Map<const Eigen::Vector3d>(vp + (t * nv + vertex) * 3) - joint;
          const double projection = (r.x() * axis.x() + r.y() * axis.y()) + r.z() * axis.z();
          const Eigen::Vector3d along = projection * axis, perp = r - along;
          const double c = joint.y() + along.y(), a = perp.y(), b = axis.cross(perp).y();
          const double amplitude = std::hypot(a, b);
          if (c + a >= 0 || c + amplitude < 0 || amplitude == 0) continue;
          const double need = std::atan2(b, a) - std::acos(std::clamp(-c / amplitude, -1., 1.));
          if (need >= 0) theta = std::max(theta, need);
        }
        theta = std::min(theta, toe_cap);
        if (theta > 0) {
          const Eigen::Vector3d rotvec = (foot_global.transpose() * axis) * theta;
          // scipy Rotation.from_rotvec uses the norm of the entire vector.
          const double angle = rotvec.norm();
          const Eigen::Matrix3d lift = Eigen::AngleAxisd(angle, rotvec / angle).toRotationMatrix();
          Eigen::Map<Matrix3r> rotation(local.data_ptr<double>() + ((s + t) * nj + ti) * 9);
          rotation = (lift * rotation).eval();
        }
        angles.data_ptr<double>()[(s + t) * 2 + side] = theta * 180. / std::numbers::pi;
      }
    }
  }
  return {local, angles};
}

struct ClipResult {
  at::Tensor poses, transl;
  umr::Cache meta;
  std::string bvh;
  Json record;
};
ClipResult convert_clip(const fs::path &path, const SomaConversionBody &body,
                        const Options &options, const Roots &roots) {
  const auto motion = load_bvh(path, Eigen::Matrix3d::Identity(), CM_TO_M);
  if (!(std::abs(motion.fps - fps) < 1e-6))
    throw std::invalid_argument("LAFAN1 expects 30 fps: " + path.string());
  const int64_t frames = motion.num_frames(), nj = body.names.size();
  if (frames == 0) throw std::invalid_argument("empty LAFAN1 clip: " + path.string());
  if (nj != 77) throw std::runtime_error("LAFAN1 conversion requires SOMA77");
  std::vector<int64_t> keep(frames);
  std::iota(keep.begin(), keep.end(), 0);
  auto local = transfer(motion, keep, body).to(at::kDouble).contiguous();
  std::vector<int64_t> si, bi;
  for (const auto &[soma, bvh] : position_pairs) {
    si.push_back(body.idx(soma)); bi.push_back(motion.index(bvh));
  }
  const size_t fit_count = options.root_fit == "legs" ? 6 : position_pairs.size();
  auto transl = at::zeros({frames, 3}, at::kDouble);
  auto joints = at::zeros({frames, nj, 3}, at::kDouble);
  std::vector<double> low(frames);
  for (int64_t s = 0; s < frames; s += batch_size) {
    const int64_t e = std::min(s + batch_size, frames);
    auto output = body.pose(local.slice(0, s, e), at::zeros({e - s, 3}, at::kDouble));
    auto j = output.joints.to(at::kDouble).contiguous();
    auto minimum = std::get<0>(output.vertices.select(2, 1).min(1)).to(at::kDouble).contiguous();
    for (int64_t t = s; t < e; ++t) {
      Eigen::Vector3d tr = Eigen::Vector3d::Zero();
      for (size_t k = 0; k < fit_count; ++k)
        tr += motion.pos[t * motion.names.size() + bi[k]] -
            Eigen::Map<const Eigen::Vector3d>(j.data_ptr<double>() + ((t - s) * nj + si[k]) * 3);
      tr /= double(fit_count);
      Eigen::Map<Eigen::Vector3d>(transl.data_ptr<double>() + t * 3) = tr;
      low[t] = minimum.data_ptr<double>()[t - s] + tr.y();
    }
    joints.slice(0, s, e).copy_(j + transl.slice(0, s, e).unsqueeze(1));
  }
  const double dz = -low[0];
  transl.select(1, 1).add_(dz);
  joints.select(2, 1).add_(dz);
  for (double &height : low) height += dz;
  auto toe_angles = at::zeros({frames, 2}, at::kDouble);
  if (options.toe_lift) {
    std::tie(local, toe_angles) = lift_toes(body, local, transl);
    for (int64_t s = 0; s < frames; s += batch_size) {
      const int64_t e = std::min(s + batch_size, frames);
      auto output = body.pose(local.slice(0, s, e), transl.slice(0, s, e));
      joints.slice(0, s, e).copy_(output.joints);
      auto minimum = std::get<0>(output.vertices.select(2, 1).min(1)).to(at::kDouble).contiguous();
      std::copy_n(minimum.data_ptr<double>(), e - s, low.begin() + s);
    }
  }
  std::vector<double> errors, by_joint(position_pairs.size(), 0), positive_angles;
  errors.reserve(frames * position_pairs.size());
  for (int64_t t = 0; t < frames; ++t)
    for (size_t k = 0; k < position_pairs.size(); ++k) {
      const Eigen::Vector3d delta = Eigen::Map<const Eigen::Vector3d>(joints.data_ptr<double>() + (t * nj + si[k]) * 3) -
                                   motion.pos[t * motion.names.size() + bi[k]];
      const double error = umr::row_norm3(delta.data());
      errors.push_back(error); by_joint[k] += error;
    }
  for (int64_t i = 0; i < toe_angles.numel(); ++i)
    if (toe_angles.data_ptr<double>()[i] > 0) positive_angles.push_back(toe_angles.data_ptr<double>()[i]);
  Json rec = {{"clip", path.stem().string()}, {"frames", frames}, {"fps", fps},
              {"ground_offset_m", rounded(dz, 5)},
              {"joint_err_mean_mm", 1000. * std::accumulate(errors.begin(), errors.end(), 0.) / errors.size()},
              {"joint_err_p99_mm", 1000. * percentile(errors, 99)}};
  rec["joint_err_by_joint_mm"] = Json::object();
  for (size_t k = 0; k < position_pairs.size(); ++k)
    rec["joint_err_by_joint_mm"][position_pairs[k].first] = rounded(1000. * by_joint[k] / frames, 1);
  rec["lowest_vertex_p1_p5_p50_mm"] = Json::array();
  for (double p : {1., 5., 50.}) rec["lowest_vertex_p1_p5_p50_mm"].push_back(rounded(1000. * percentile(low, p), 1));
  rec["toe_lift_frames_pct"] = rounded(100. * positive_angles.size() / (frames * 2), 1);
  rec["toe_lift_deg_p50_p99_max"] = Json::array();
  for (double p : {50., 99., 100.})
    rec["toe_lift_deg_p50_p99_max"].push_back(positive_angles.empty() ? 0. : rounded(percentile(positive_angles, p), 1));
  const auto text = soma_bvh_text(body.rest_joints, local, transl, fps);
  if (options.check_bvh) {
    auto [names, positions] = bvh_fk(text);
    if (positions.size() != size_t(frames) * names.size())
      throw std::runtime_error("SOMA BVH readback frame count mismatch");
    double maximum = 0;
    for (int64_t j = 0; j < nj; ++j) {
      const auto found = std::find(names.begin(), names.end(), body.names[j]);
      if (found == names.end()) throw std::runtime_error("SOMA BVH readback missing " + body.names[j]);
      const size_t k = std::distance(names.begin(), found);
      for (int64_t t = 0; t < frames; ++t)
        maximum = std::max(maximum, (positions[t * names.size() + k] / 100. -
            Eigen::Map<const Eigen::Vector3d>(joints.data_ptr<double>() + (t * nj + j) * 3)).cwiseAbs().maxCoeff());
    }
    rec["bvh_readback_max_mm"] = 1000. * maximum;
  }
  auto scalar = [](double value) { return umr::tensor_array(at::scalar_tensor(value, at::kDouble)); };
  umr::Cache meta = {
      {"fps", scalar(fps)}, {"up", umr::unicode_scalar("y")},
      {"frame_start", umr::tensor_array(at::scalar_tensor(0, at::kLong))},
      {"source_file", umr::unicode_scalar(rel(path, roots))},
      {"ground_offset_m", scalar(dz)},
      {"rest_joints", umr::tensor_array(body.rest_joints.to(at::kFloat))},
      {"rest_ground_y", scalar(body.rest_ground_y)},
      {"joint_parents", umr::tensor_array(at::tensor(body.parents, at::kLong))}};
  return {soma_rotvec(local).to(at::kFloat), transl.to(at::kFloat), std::move(meta), text, std::move(rec)};
}
} // namespace

int lafan_soma_main(int argc, char **argv) {
  Options options;
  Roots r;
  try {
    r = roots();
  } catch (const std::exception &e) {
    std::cerr << "lafan1-to-soma: " << e.what() << '\n';
    return 1;
  }
  try {
    options = parse_options(argc, argv, r);
  } catch (const std::exception &e) {
    std::cerr << "lafan1-to-soma: " << e.what() << '\n';
    return 2;
  }
  if (options.help) {
    std::cout << "lafan1-to-soma [--clips [CLIP ...]] [--raw-dir DIR] [--out-dir DIR]\n"
                 "  [--root-fit {legs,all}] [--foot-offset {bone,flat}] [--no-bvh]\n"
                 "  [--toe-lift | --no-toe-lift] [--fit-trunk | --no-fit-trunk]\n"
                 "  [--check-bvh] [--shard i/n] [--soma-assets DIR]\n"
                 "Defaults: all clips, root-fit legs, foot-offset flat, toe-lift and fit-trunk enabled, shard 0/1.\n";
    return 0;
  }
  try {
    at::NoGradGuard guard;
    at::set_num_threads(1);
    const auto all_paths = bvh_paths(options.raw);
    if (options.clips.empty())
      for (const auto &path : all_paths) options.clips.push_back(path.stem().string());
    std::vector<std::string> clips;
    for (size_t i = options.shard_index; i < options.clips.size(); i += options.shard_count)
      clips.push_back(options.clips[i]);
    Json converter = {{"tool", "convert_lafan1_to_soma"},
                      {"body_model", "SOMA-X soma identity (PCA 0) + bone-length scales"},
                      {"rig", "SOMA 78-joint (enable_procedural_transforms=False), no correctives"},
                      {"fps", fps}, {"foot_offset", options.foot_offset},
                      {"root_fit", options.root_fit}, {"fit_trunk", options.fit_trunk},
                      {"toe_lift_max_deg", options.toe_lift ? Json(60.) : Json(nullptr)},
                      {"ground", "per clip: lowest mesh vertex of frame 0 at y = 0"},
                      {"up", "y"}, {"unit", "meters"}};
    const auto rig = lafan_rig();
    SomaPairs fit_pairs;
    for (const auto &[soma, bvh] : position_pairs)
      fit_pairs.emplace_back(soma, bvh, soma.find("Toe") != std::string::npos ? 0. : 1.);
    fs::create_directories(options.out);
    std::map<std::string, std::unique_ptr<SomaConversionBody>> bodies;
    Json records = Json::array();
    for (const auto &clip : clips) {
      const auto t0 = std::chrono::steady_clock::now();
      const auto source = options.raw / (clip + ".bvh");
      const auto underscore = clip.rfind('_');
      if (underscore == std::string::npos || underscore + 1 == clip.size())
        throw std::invalid_argument("LAFAN1 clip requires a subject suffix: " + clip);
      const auto subject = clip.substr(underscore + 1);
      auto found = bodies.find(subject);
      if (found == bodies.end()) {
        auto body = std::make_unique<SomaConversionBody>(lafan_soma_virtual_rest(source),
            options.foot_offset, rig, options.assets);
        if (options.fit_trunk) {
          std::vector<BvhMotion> motions;
          motions.reserve(fit_clips);
          for (const auto &path : all_paths) {
            if (!path.stem().string().ends_with("_" + subject)) continue;
            motions.push_back(load_bvh(path, Eigen::Matrix3d::Identity(), CM_TO_M));
            if (motions.size() == fit_clips) break;
          }
          if (motions.empty()) throw std::runtime_error("no trunk-fit clips for " + subject);
          std::vector<SomaFitSample> samples;
          for (const auto &motion : motions) {
            std::vector<int64_t> keep;
            for (int64_t i = 0; i < int64_t(motion.num_frames()); i += fit_stride) keep.push_back(i);
            samples.push_back({&motion, std::move(keep)});
          }
          std::cout << Json{{"subject", subject}, {"trunk_fit", body->fit_to_motion(samples, fit_pairs)}}.dump() << std::endl;
        }
        found = bodies.emplace(subject, std::move(body)).first;
      }
      const auto &body = *found->second;
      auto result = convert_clip(source, body, options, r);
      const auto output = options.out / (clip + ".npz");
      result.meta.emplace_back("converter", umr::unicode_scalar(converter_json(converter)));
      save_soma_npz(output, body, result.poses, result.transl, result.meta);
      if (!options.no_bvh) write_text(options.out / (clip + ".bvh"), result.bvh);
      result.record["wall_s"] = rounded(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), 2);
      result.record["output"] = rel(output, r);
      Json progress;
      for (const auto *key : {"clip", "frames", "joint_err_mean_mm", "joint_err_p99_mm",
                             "lowest_vertex_p1_p5_p50_mm", "toe_lift_frames_pct",
                             "toe_lift_deg_p50_p99_max", "bvh_readback_max_mm", "wall_s"})
        progress[key] = result.record.contains(key) ? result.record.at(key) : Json(nullptr);
      std::cout << progress.dump() << std::endl;
      records.push_back(std::move(result.record));
    }
    Json scales = Json::object(), fits = Json::object();
    for (const auto &[subject, body] : bodies) {
      scales[subject] = body->scale_report;
      fits[subject] = options.fit_trunk ? body->fit_report : Json(nullptr);
    }
    const auto name = options.shard_count == 1 ? "conversion_summary.json" :
        "conversion_summary_" + std::to_string(options.shard_index) + ".json";
    write_text(options.out / name, Json{{"converter", converter}, {"bone_scales", scales},
        {"trunk_fit", fits}, {"clips", records}}.dump(1));
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "lafan1-to-soma: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
