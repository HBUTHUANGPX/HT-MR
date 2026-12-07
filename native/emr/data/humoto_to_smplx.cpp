#include "humoto.hpp"
#include "humoto_io.hpp"
#include <ATen/Parallel.h>
#include <algorithm>
#include <chrono>
#include <iostream>
namespace fs = std::filesystem;
namespace htmr::emr::data {
namespace {
using namespace humoto_detail;
Json metadata(double fps, const Conversion &c) {
  return {{"tool", "scripts/data/hoi/humoto_to_smplx.py"},
          {"version", 1},
          {"fps", fps},
          {"source_fps", 24.},
          {"body_model", "SMPL-X neutral, 16 betas, flat_hand_mean=True"},
          {"hand_model", "MANO (side models), 10 betas, flat_hand_mean=True"},
          {"source_root", "raw_datasets/hoi/humoto"},
          {"limb_fit", c.limb_fit},
          {"mano_fit", c.mano_fit}};
}
std::vector<double> values(at::Tensor t) {
  t = t.to(at::kDouble).contiguous();
  return {t.data_ptr<double>(), t.data_ptr<double>() + t.numel()};
}
void save(const fs::path &p, const Conversion &c, const Json &meta) {
  auto &v = c.value;
  auto &r = v.raw;
  int64_t T = r.times.size(), J = r.joint_names.size();
  umr::Cache fields;
  auto add = [&](std::string k, at::Tensor t) {
    fields.emplace_back(k, umr::tensor_array(t));
  };
  add("poses", v.poses);
  add("trans", v.translation);
  add("betas", v.betas.reshape({-1}));
  fields.emplace_back("gender", umr::unicode_scalar("neutral"));
  add("flat_hand_mean", at::scalar_tensor(true, at::kBool));
  add("fps", at::scalar_tensor(r.fps, at::kDouble));
  add("source_fps", at::scalar_tensor(24., at::kDouble));
  add("times", at::tensor(r.times, at::kDouble));
  add("floor_z", at::scalar_tensor(0., at::kDouble));
  add("ground_offset_z", at::scalar_tensor(v.ground_offset, at::kDouble));
  auto mix = at::empty({T, J, 3}, at::kDouble);
  auto *mp = mix.data_ptr<double>();
  for (int64_t t = 0; t < T; ++t)
    for (int64_t j = 0; j < J; ++j) {
      auto P = r.joint_global[t][j];
      *mp++ = P(0, 3);
      *mp++ = -P(2, 3);
      *mp++ = P(1, 3);
    }
  add("mixamo_joints", mix);
  fields.emplace_back("mixamo_joint_names",
                      umr::unicode_strings(r.joint_names));
  std::vector<std::string> names;
  std::vector<int64_t> vo{0}, fo{0};
  for (auto &o : r.objects) {
    names.push_back(o.name);
    vo.push_back(vo.back() + o.mesh.vertices.size());
    fo.push_back(fo.back() + o.mesh.faces.size());
  }
  fields.emplace_back("object_names", umr::unicode_strings(names));
  auto verts = at::empty({vo.back(), 3}, at::kDouble),
       faces = at::empty({fo.back(), 3}, at::kLong),
       poses = at::empty({T, int64_t(names.size()), 4, 4}, at::kDouble);
  double *vp = verts.data_ptr<double>();
  int64_t *fp = faces.data_ptr<int64_t>();
  for (auto &o : r.objects) {
    for (auto &v : o.mesh.vertices)
      for (int j = 0; j < 3; ++j)
        *vp++ = v[j];
    for (auto &f : o.mesh.faces)
      for (int j = 0; j < 3; ++j)
        *fp++ = f[j];
  }
  double *pp = poses.data_ptr<double>();
  for (int64_t t = 0; t < T; ++t)
    for (auto &o : r.objects) {
      auto P = o.poses[t];
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
          *pp++ = i == 1 ? -P(2, j) : i == 2 ? P(1, j) : P(i, j);
    }
  add("object_vertices", verts);
  add("object_faces", faces);
  add("object_vertex_offsets", at::tensor(vo, at::kLong));
  add("object_face_offsets", at::tensor(fo, at::kLong));
  add("object_poses", poses);
  add("mano_betas", v.mano_betas.reshape({-1}));
  for (int s = 0; s < 2; ++s) {
    std::string prefix = s ? "mano_left_" : "mano_right_";
    add(prefix + "rot", v.hand_poses[s].select(1, 0));
    add(prefix + "pose", v.hand_poses[s].slice(1, 1).reshape({T, 45}));
    add(prefix + "trans", v.hand_translation[s]);
  }
  nlohmann::json sorted = meta;
  fields.emplace_back("meta", umr::unicode_scalar(metadata_json(sorted)));
  umr::publish_result_npz(p, fields, true);
}
} // namespace
int humoto_to_smplx_main(int argc, char **argv) {
  std::vector<std::string> names;
  fs::path root, out;
  double fps = 30.;
  bool ik = true, skip = false;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string key = argv[i], value;
      if (key == "--") {
        while (++i < argc)
          names.emplace_back(argv[i]);
        break;
      }
      auto eq = key.starts_with("--") ? key.find('=') : std::string::npos;
      if (eq != std::string::npos) {
        value = key.substr(eq + 1);
        key.resize(eq);
      }
      if (key == "--help" || key == "-h") {
        std::cout << "Convert HUMOTO GLB to SMPL-X + MANO + objects.\nUsage: "
                     "humoto-to-smplx [sequences ...] [--root PATH] [--out-dir "
                     "PATH] [--fps FPS] [--no-arm-ik] [--skip-existing]\n";
        return 0;
      }
      if (key == "--no-arm-ik" || key == "--skip-existing") {
        if (eq != std::string::npos)
          throw std::invalid_argument("flag takes no value: " + key);
        if (key == "--no-arm-ik")
          ik = false;
        else
          skip = true;
      } else if (key == "--root" || key == "--out-dir" || key == "--fps") {
        if (eq == std::string::npos)
          value = argument(i, argc, argv, key);
        if (key == "--root")
          root = value;
        else if (key == "--out-dir")
          out = value;
        else {
          size_t n;
          fps = std::stod(value, &n);
          if (n != value.size() || !std::isfinite(fps) || fps <= 0)
            throw std::invalid_argument("invalid fps");
        }
      } else if (key.starts_with('-'))
        throw std::invalid_argument("unrecognized argument: " + key);
      else
        names.push_back(key);
    }
  } catch (const std::exception &e) {
    std::cerr << "humoto-to-smplx: " << e.what() << '\n';
    return 2;
  }
  try {
    auto r = humoto_detail::roots();
    if (root.empty())
      root = env("EMR_HUMOTO_DIR", r.data / "raw_datasets/hoi/humoto");
    if (!fs::is_directory(root / "humoto"))
      throw std::runtime_error("HUMOTO directory not found: " + root.string());
    if (out.empty())
      out = r.data / "datasets/hoi/humoto_smplx";
    if (names.empty()) {
      for (auto &e : fs::directory_iterator(root / "humoto"))
        if (fs::is_regular_file(e.path() /
                                (e.path().filename().string() + ".glb")))
          names.push_back(e.path().filename().string());
      std::sort(names.begin(), names.end());
    }
    fs::create_directories(out);
    Json old = fs::is_regular_file(out / "conversion_summary.json")
                   ? read_json(out / "conversion_summary.json")
                   : Json::object();
    std::optional<Conversion> character;
    Json records = Json::object();
    if (old.contains("clips"))
      for (auto &rec : old["clips"])
        records[rec["clip"].get<std::string>()] = rec;
    hoi::HumotoInputOptions options;
    options.fps = fps;
    options.arm_ik_to_mano = ik;
    options.body_models = environment_root("EMR_BODY_MODELS_DIR",
                                           r.data / "body_models", r.package);
    options.mano_models =
        environment_root("EMR_MANO_DIR", r.data / "body_models", r.package);
    at::set_num_threads(1);
    for (auto &name : names) {
      auto output = out / (name + ".npz");
      if (skip && fs::is_regular_file(output))
        continue;
      auto begin = std::chrono::steady_clock::now();
      if (character) {
        auto bind = hoi::read_humoto_raw(root, name, fps).joint_bind;
        auto &first = character->value.raw.joint_bind;
        if (bind.size() != first.size())
          throw std::runtime_error(
              name +
              ": the character's bind pose differs from the first sequence's");
        for (size_t j = 0; j < bind.size(); ++j)
          if ((bind[j] - first[j]).cwiseAbs().maxCoeff() > 1e-5)
            throw std::runtime_error(name +
                                     ": the character's bind pose differs from "
                                     "the first sequence's");
      }
      auto c = convert(root, name, options, character ? &*character : nullptr);
      if (character) {
        auto &a = character->value.raw.joint_bind;
        auto &b = c.value.raw.joint_bind;
        double error = 0;
        if (a.size() != b.size())
          throw std::runtime_error(
              name +
              ": the character's bind pose differs from the first sequence's");
        for (size_t k = 0; k < a.size(); ++k)
          error = std::max(error, (a[k] - b[k]).cwiseAbs().maxCoeff());
        if (error > 1e-5)
          throw std::runtime_error(
              name +
              ": the character's bind pose differs from the first sequence's");
      }
      auto meta = metadata(fps, c);
      meta["source"] =
          "raw_datasets/hoi/humoto/humoto/" + name + "/" + name + ".glb";
      meta["arm_ik_to_mano"] = ik;
      fs::create_directories(output.parent_path());
      save(output, c, meta);
      auto relative =
          fs::absolute(output).lexically_normal().lexically_relative(
              fs::absolute(r.data).lexically_normal());
      std::string path = relative.empty() || *relative.begin() == ".."
                             ? output.filename().string()
                             : relative.generic_string();
      auto rec = c.report;
      rec["wall_s"] =
          std::nearbyint(std::chrono::duration<double>(
                             std::chrono::steady_clock::now() - begin)
                             .count() *
                         100) /
          100.;
      rec["output"] = path;
      records[name] = rec;
      Json line;
      for (auto key : {"clip", "frames", "objects", "body_joint_err_mean_mm",
                       "smplx_fingertip_err_mean_mm", "wall_s"})
        line[key] = rec[key];
      std::cout << line.dump() << "\n   mano " << rec["mano"].dump()
                << std::endl;
      if (!character)
        character = std::move(c);
    }
    if (character) {
      Json clips = Json::array();
      std::map<std::string, Json> sorted;
      for (auto it = records.begin(); it != records.end(); ++it)
        sorted[it.key()] = it.value();
      for (auto &[k, v] : sorted)
        clips.push_back(v);
      write_json(out / "conversion_summary.json",
                 {{"converter", metadata(fps, *character)},
                  {"betas", values(character->value.betas)},
                  {"mano_betas", values(character->value.mano_betas)},
                  {"clips", clips}});
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "humoto-to-smplx: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
