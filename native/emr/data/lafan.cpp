// Native wrapper of scripts/data/locomotion/lafan1_to_smplx.py.
#include "lafan.hpp"
#include "roots.hpp"
#include "umr/lafan.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <unistd.h>
namespace htmr::emr::data {
namespace fs = std::filesystem;
using Json = nlohmann::ordered_json;
namespace {
struct Options {
  fs::path bvh, out, model;
  std::string ground = "first_frame_mesh_min";
  std::vector<std::string> clips;
};
Options parse(int argc, char **argv, const Roots &r) {
  Options o{r.raw / "lafan1", r.datasets / "lafan1_smplx", r.body_models};
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i], v;
    auto eq = key.find('=');
    bool assigned = eq != std::string::npos;
    if (assigned) {
      v = key.substr(eq + 1);
      key.resize(eq);
    }
    if (key == "--clips") {
      if (assigned)
        o.clips.push_back(v);
      else
        while (i + 1 < argc && !std::string(argv[i + 1]).starts_with("-"))
          o.clips.emplace_back(argv[++i]);
      continue;
    }
    if (key != "--bvh-dir" && key != "--out-dir" &&
        key != "--body-model-root" && key != "--ground-align")
      throw std::invalid_argument("unrecognized argument: " + key);
    if (!assigned) {
      if (i + 1 >= argc || std::string(argv[i + 1]).starts_with("-"))
        throw std::invalid_argument("expected value for " + key);
      v = argv[++i];
    }
    if (key == "--bvh-dir")
      o.bvh = v;
    else if (key == "--out-dir")
      o.out = v;
    else if (key == "--body-model-root")
      o.model = v;
    else
      o.ground = v;
  }
  if (o.ground != "none" && o.ground != "first_frame_mesh_min")
    throw std::invalid_argument("invalid --ground-align: " + o.ground);
  return o;
}
struct Temporary {
  fs::path path;
  Temporary() {
    auto s = (fs::temp_directory_path() / "htmr-lafan-XXXXXX").string();
    std::vector<char> b(s.begin(), s.end());
    b.push_back(0);
    auto p = mkdtemp(b.data());
    if (!p)
      throw std::runtime_error("cannot create conversion scratch");
    path = p;
  }
  ~Temporary() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};
const umr::Array &field(const umr::Cache &c, const std::string &name) {
  for (auto &[k, v] : c)
    if (k == name)
      return v;
  throw std::runtime_error("upstream field missing: " + name);
}
void replace(umr::Cache &c, const std::string &name, umr::Array a) {
  for (auto &[k, v] : c)
    if (k == name) {
      v = std::move(a);
      return;
    }
  c.emplace_back(name, std::move(a));
}
// Ground alignment uses smplx.create defaults (non-flat hand means).
// The shared upstream converter only needs its first 22 joints; the mesh
// evaluated here additionally depends on those means through pose blend/LBS.
double ground_offset(const fs::path &root, at::Tensor betas, at::Tensor poses,
                     at::Tensor trans) {
  using at::indexing::Slice;
  auto c = umr::load_cache(root / "smplx/SMPLX_NEUTRAL.npz");
  auto load = [&](const std::string &name) {
    return umr::array_tensor(field(c, name)).to(at::kFloat);
  };
  auto dirs = load("shapedirs");
  int64_t count = betas.size(1), expr_start = dirs.size(2) < 400 ? 10 : 300;
  auto shape = at::cat(
      {dirs.slice(2, 0, count), dirs.slice(2, expr_start, expr_start + 10)}, 2);
  auto components = at::cat({betas, at::zeros({1, 10}, at::kFloat)}, 1);
  auto shaped =
      load("v_template") + at::einsum("bl,mkl->bmk", {components, shape});
  auto joints = at::einsum("bik,ji->bjk", {shaped, load("J_regressor")});
  auto pose = poses.slice(0, 0, 1).reshape({1, 55, 3}).clone();
  pose.slice(1, 25, 40).add_(load("hands_meanl").reshape({1, 15, 3}));
  pose.slice(1, 40, 55).add_(load("hands_meanr").reshape({1, 15, 3}));
  auto vectors = pose.reshape({-1, 3});
  auto angle = at::norm(vectors + 1e-8, 2, {1}, true),
       direction = vectors / angle;
  auto cosine = at::cos(angle).unsqueeze(1), sine = at::sin(angle).unsqueeze(1);
  auto split = direction.split(1, 1);
  auto x = split[0], y = split[1], z = split[2],
       zero = at::zeros({vectors.size(0), 1}, at::kFloat);
  auto K =
      at::cat({zero, -z, y, z, zero, -x, -y, x, zero}, 1).reshape({-1, 3, 3});
  auto rotation = (at::eye(3, at::kFloat).unsqueeze(0) + sine * K +
                   (1 - cosine) * at::bmm(K, K))
                      .reshape({1, 55, 3, 3});
  auto feature =
      (rotation.slice(1, 1) - at::eye(3, at::kFloat)).reshape({1, -1});
  auto pd = load("posedirs");
  auto posed =
      shaped +
      at::matmul(feature, pd.reshape({-1, pd.size(2)}).t()).reshape({1, -1, 3});
  auto parents = load("kintree_table").select(0, 0).to(at::kLong).contiguous();
  parents[0] = -1;
  auto columns = joints.unsqueeze(-1), relative = columns.clone();
  relative.slice(1, 1).sub_(columns.index_select(1, parents.slice(0, 1)));
  auto local =
      at::cat(
          {at::constant_pad_nd(rotation.reshape({-1, 3, 3}), {0, 0, 0, 1}, 0),
           at::constant_pad_nd(relative.reshape({-1, 3, 1}), {0, 0, 0, 1}, 1)},
          2)
          .reshape({1, 55, 4, 4});
  std::vector<at::Tensor> chain{local.select(1, 0)};
  for (int j = 1; j < 55; ++j)
    chain.push_back(at::matmul(chain.at(parents.data_ptr<int64_t>()[j]),
                               local.select(1, j)));
  auto transforms = at::stack(chain, 1);
  auto rel_transforms =
      transforms -
      at::constant_pad_nd(
          at::matmul(transforms, at::constant_pad_nd(columns, {0, 0, 0, 1}, 0)),
          {3, 0, 0, 0, 0, 0, 0, 0}, 0);
  auto blend = at::matmul(load("weights").unsqueeze(0),
                          rel_transforms.reshape({1, 55, 16}))
                   .reshape({1, -1, 4, 4});
  auto homo = at::cat({posed, at::ones({1, posed.size(1), 1}, at::kFloat)}, 2);
  auto vertices = at::matmul(blend, homo.unsqueeze(-1))
                      .index({Slice(), Slice(), Slice(0, 3), 0}) +
                  trans.slice(0, 0, 1).unsqueeze(1);
  return -vertices.select(0, 0).select(1, 2).min().item<float>();
}
Json convert(const std::string &clip, const Options &o, const Roots &r,
             const Json &commits) {
  Temporary tmp;
  auto source = o.bvh / (clip + ".bvh"), dest = o.out / (clip + ".npz");
  auto t0 = std::chrono::steady_clock::now();
  umr::convert_lafan(source, o.model, tmp.path / "raw.npz", "smplx");
  double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
          .count();
  auto c = umr::load_cache(tmp.path / "raw.npz");
  auto poses = umr::array_tensor(field(c, "poses")),
       trans = umr::array_tensor(field(c, "trans"));
  auto betas = umr::array_tensor(field(c, "betas")).reshape({1, -1});
  int64_t n = poses.size(0);
  double offset = 0;
  if (o.ground == "first_frame_mesh_min") {
    offset = ground_offset(o.model, betas, poses, trans);
    trans = trans.clone();
    trans.select(1, 2).add_(float(offset));
    replace(c, "trans", umr::tensor_array(trans));
  }
  auto scalar = [&](double x) {
    return umr::tensor_array(at::scalar_tensor(x, at::kDouble));
  };
  c.emplace_back("ground_offset_z", scalar(offset));
  c.emplace_back("root_orient", umr::tensor_array(poses.select(1, 0).clone()));
  c.emplace_back(
      "pose_body",
      umr::tensor_array(poses.slice(1, 1, 22).reshape({n, 63}).clone()));
  double fps = umr::array_tensor(field(c, "mocap_frame_rate")).item<double>();
  c.emplace_back("fps", scalar(fps));
  c.emplace_back("output_up", umr::unicode_scalar("z"));
  c.emplace_back("frame_start",
                 umr::tensor_array(at::scalar_tensor(0, at::kLong)));
  c.emplace_back("source_file", umr::unicode_scalar(rel(source, r)));
  nlohmann::json converter = {
      {"tool", "lafan_to_smplx"},
      {"lafan_to_smplx_commit", commits.at("lafan_to_smplx")},
      {"gmr_commit", commits.at("gmr")},
      {"body_model", "SMPL-X neutral (smplx/SMPLX_NEUTRAL.npz)"},
      {"device", "cpu"},
      {"wall_s", wall},
      {"ground_align", o.ground},
      {"ground_offset_z", offset}};
  // Python json.dumps(sort_keys=True) uses a space after each separator.
  std::string serialized;
  bool quoted = false, escaped = false;
  for (char ch : converter.dump()) {
    serialized += ch;
    if (escaped) {
      escaped = false;
      continue;
    }
    if (quoted && ch == '\\') {
      escaped = true;
      continue;
    }
    if (ch == '\"')
      quoted = !quoted;
    if (!quoted && (ch == ',' || ch == ':'))
      serialized += ' ';
  }
  c.emplace_back("converter", umr::unicode_scalar(serialized));
  fs::create_directories(o.out);
  umr::save_result_npz(dest, c, false);
  return Json{{"clip", clip},
              {"frames", n},
              {"fps", fps},
              {"frame_start", 0},
              {"wall_s", wall},
              {"ground_align", o.ground},
              {"ground_offset_z", offset},
              {"output", rel(dest, r)}};
}
} // namespace
int lafan_main(int argc, char **argv) {
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "--bvh-dir" || arg == "--out-dir" ||
        arg == "--body-model-root" || arg == "--ground-align") {
      ++i;
      continue;
    }
    if (arg == "--help" || arg == "-h") {
      std::cout << "lafan1-to-smplx [--clips [CLIP ...]] [--bvh-dir DIR] "
                   "[--out-dir DIR]\n  [--body-model-root DIR] [--ground-align "
                   "{first_frame_mesh_min,none}]\n";
      return 0;
    }
  }
  auto r = roots();
  Options o;
  try {
    o = parse(argc, argv, r);
  } catch (const std::exception &e) {
    std::cerr << "lafan1-to-smplx: " << e.what() << '\n';
    return 2;
  }
  try {
    at::NoGradGuard guard;
    if (o.clips.empty()) {
      if (fs::exists(o.bvh))
        for (auto &e : fs::directory_iterator(o.bvh))
          if (e.path().extension() == ".bvh")
            o.clips.push_back(e.path().stem().string());
      std::sort(o.clips.begin(), o.clips.end());
    }
    Json commits{
        {"lafan_to_smplx", git_commit(r.third_party / "lafan_to_smplx")},
        {"gmr", git_commit(r.third_party / "GMR")}};
    std::map<std::string, Json> existing;
    auto summary = o.out / "conversion_summary.json";
    if (fs::exists(summary)) {
      std::ifstream f(summary);
      auto j = Json::parse(f);
      for (auto &e : j.at("clips"))
        existing[e.at("clip").get<std::string>()] = e;
    }
    for (auto &clip : o.clips) {
      auto info = convert(clip, o, r, commits);
      std::cout << info.dump() << std::endl;
      existing[clip] = std::move(info);
    }
    Json clips = Json::array();
    for (auto &[k, v] : existing)
      clips.push_back(v);
    std::ofstream f(summary);
    if (!f)
      throw std::runtime_error("cannot write " + summary.string());
    f << Json{{"converter_commits", commits}, {"clips", clips}}.dump(2);
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "lafan1-to-smplx: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
