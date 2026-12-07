#include "emr/dexterous/geometry_backend.hpp"
#include "dataset_inputs_humoto_convert.hpp"
#include "umr/smplx.hpp"
#include <cmath>
#include <numeric>
namespace htmr::emr::hoi {
HumanMotion dataset_smplx_motion(const SmplxParams &,
                                 const std::filesystem::path &, int);
namespace {
ManoMatrix matrix(at::Tensor t) {
  t = t.to(at::kDouble).contiguous();
  return Eigen::Map<ManoMatrix>(t.data_ptr<double>(), t.size(0), t.size(1));
}
std::filesystem::path path(const std::filesystem::path &root, bool left) {
  auto dir = std::filesystem::is_directory(root) ? root : root.parent_path();
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto p =
          dir / sub / (std::string(left ? "MANO_LEFT" : "MANO_RIGHT") + ext);
      if (std::filesystem::is_regular_file(p))
        return p;
    }
  throw std::invalid_argument("HUMOTO MANO model absent");
}
void mirror(Points &p) {
  for (auto &v : p) {
    Vec3 q;
    for (int i = 0; i < 3; ++i) {
      double x = 0;
      for (int k = 0; k < 3; ++k)
        x = std::fma(v[k], i == k ? (i == 0 ? -1. : 1.) : 0., x);
      q[i] = x;
    }
    v = q;
  }
}
std::array<NativeHoiHand, 2> hands(const DatasetHumotoConversion &c,
                                   const std::filesystem::path &models,
                                   const std::vector<int64_t> &ids) {
  auto idx = at::from_blob(const_cast<int64_t *>(ids.data()),
                           {int64_t(ids.size())}, at::kLong);
  std::array<NativeHoiHand, 2> out;
  auto right = path(models, false), left = path(models, true);
  for (int s = 0; s < 2; ++s) {
    auto &h = out[s];
    h.model = right;
    h.reposing_mirrored = s;
    h.template_name = s ? "humoto_betas (mirrored)" : "humoto_betas";
    auto original = matrix(c.hand_templates[s]);
    h.template_vertices = original;
    if (s)
      h.template_vertices.col(0) = -h.template_vertices.col(0);
    auto &p = h.reposing;
    p.global_orient = matrix(c.hand_poses[s].select(1, 0).index_select(0, idx));
    p.hand_pose = matrix(
        c.hand_poses[s].slice(1, 1).reshape({-1, 45}).index_select(0, idx));
    p.translation = matrix(c.hand_translation[s].index_select(0, idx));
    if (s) {
      for (int i = 1; i < 3; ++i)
        p.global_orient.col(i) = -p.global_orient.col(i);
      for (int i = 0; i < 45; ++i)
        if (i % 3)
          p.hand_pose.col(i) = -p.hand_pose.col(i);
      auto offset = mano_mirror_translation_offset(right, left, original);
      for (int64_t t = 0; t < p.translation.rows(); ++t) {
        Points v{p.translation.row(t).transpose()};
        mirror(v);
        p.translation.row(t) = (v[0] + offset).transpose();
      }
    }
    ManoOptions opts;
    opts.flat_hand_mean = true;
    opts.template_vertices = h.template_vertices;
    NativeManoModel model(right, opts);
    h.world = model.forward(p);
    h.rest = model.flat_rest();
    if (s) {
      for (auto &v : h.world.vertices)
        mirror(v);
      for (auto &kp : h.world.keypoints) {
        Points p(kp.begin(), kp.end());
        mirror(p);
        std::copy(p.begin(), p.end(), kp.begin());
      }
      h.world.right = false;
    }
  }
  return out;
}
} // namespace
NativeHoiInput load_humoto_hoi_input(const std::filesystem::path &root,
                                     const std::string &sequence,
                                     const HumotoInputOptions &o) {
  if (!std::isfinite(o.fps) || o.fps <= 0 || !std::isfinite(o.crop_threshold) ||
      o.crop_threshold < 0 || !std::isfinite(o.contact_pad_s) ||
      o.contact_pad_s < 0 || (o.max_frames && !*o.max_frames))
    throw std::invalid_argument("HUMOTO options");
  auto slash = sequence.find('/');
  auto name = sequence.substr(0, slash);
  auto wanted = o.object_name;
  if (slash != std::string::npos) {
    auto obj = sequence.substr(slash + 1);
    if (wanted && *wanted != obj)
      throw std::invalid_argument("HUMOTO conflicting object selections");
    wanted = obj;
  }
  if (name.empty() || name == "." || name == ".." ||
      name.find('\\') != std::string::npos)
    throw std::invalid_argument("HUMOTO sequence");
  auto c = convert_humoto_raw(root, name, o);
  const int64_t T = c.raw.times.size();
  if (c.raw.objects.empty())
    throw std::invalid_argument("HUMOTO no objects");
  int64_t first = o.window ? std::max<int64_t>(0, o.window->first) : 0,
          last = o.window ? std::min<int64_t>(T, o.window->second) : T;
  if (first >= last)
    throw std::invalid_argument("HUMOTO empty window");
  std::vector<int64_t> src(last - first);
  std::iota(src.begin(), src.end(), first);
  auto all = hands(c, o.mano_models, src);
  Pose C = Pose::Identity();
  C.block<3, 3>(0, 0) << 1, 0, 0, 0, 0, -1, 0, 1, 0;
  // Keep every articulated/raw body and every sampled pose, not only the
  // selected crop.
  for (auto &obj : c.raw.objects)
    for (auto &p : obj.poses) {
      Pose q;
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
          double x = 0;
          for (int k = 0; k < 4; ++k)
            x = std::fma(C(i, k), p(k, j), x);
          q(i, j) = x;
        }
      p = q;
    }
  using Near = std::array<std::vector<unsigned char>, 2>;
  std::vector<Near> near(c.raw.objects.size());
  size_t chosen = 0;
  int64_t best = -1;
  bool found = !wanted;
  for (size_t k = 0; k < c.raw.objects.size(); ++k) {
    auto &obj = c.raw.objects[k];
    int64_t count = 0;
    for (auto &v : near[k])
      v.assign(src.size(), 0);
    for (size_t t = 0; t < src.size(); ++t) {
      auto &P = obj.poses[src[t]];
      for (int s = 0; s < 2; ++s) {
        for (auto &v : all[s].world.vertices[t]) {
          Vec3 local =
              geometry_backend::rotate(P, v - P.block<3, 1>(0, 3), true);
          for (auto &w : obj.mesh.vertices) {
            Vec3 d = local - w;
            if ((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2] <
                o.crop_threshold * o.crop_threshold) {
              near[k][s][t] = 1;
              break;
            }
          }
          if (near[k][s][t])
            break;
        }
      }
      count += near[k][0][t] || near[k][1][t];
    }
    if (wanted) {
      if (obj.name == *wanted) {
        chosen = k;
        found = true;
      }
    } else if (count > best) {
      best = count;
      chosen = k;
    }
  }
  if (!found)
    throw std::invalid_argument("HUMOTO selected object absent: " + *wanted);
  int64_t original_first = first;
  if (!o.window) {
    int64_t a = last, b = -1;
    for (size_t i = 0; i < src.size(); ++i)
      if (near[chosen][0][i] || near[chosen][1][i]) {
        a = std::min(a, src[i]);
        b = src[i];
      }
    double padding = std::nearbyint(o.contact_pad_s * o.fps);
    if (!std::isfinite(padding) || padding > double(INT64_MAX - T))
      throw std::invalid_argument("HUMOTO crop pad overflow");
    if (b >= 0) {
      first = std::max<int64_t>(first, a - int64_t(padding));
      last = std::min<int64_t>(last, b + 1 + int64_t(padding));
    }
  }
  if (o.max_frames && *o.max_frames < size_t(last - first))
    last = first + int64_t(*o.max_frames);
  NativeHoiInput out;
  out.dataset = "humoto";
  out.sequence = wanted ? name + "/" + *wanted : name;
  out.fps = o.fps;
  out.source_fps = 24.;
  out.source_frames.resize(last - first);
  std::iota(out.source_frames.begin(), out.source_frames.end(), first);
  for (auto t : out.source_frames)
    out.source_times.push_back(c.raw.times[t]);
  out.hands = hands(c, o.mano_models, out.source_frames);
  out.raw_bodies = std::move(c.raw.objects);
  out.selected_bodies = {chosen};
  out.object_mesh = out.raw_bodies[chosen].mesh;
  out.object.fps = o.fps;
  for (auto t : out.source_frames)
    out.object.object_poses.push_back(out.raw_bodies[chosen].poses[t]);
  out.object.parts.push_back(
      {out.object_mesh.vertices, out.object.object_poses});
  for (int s = 0; s < 2; ++s)
    for (auto t : out.source_frames)
      out.contacts[s].crop_proximity.push_back(
          near[chosen][s][t - original_first]);
  auto idx = at::from_blob(out.source_frames.data(),
                           {int64_t(out.source_frames.size())}, at::kLong);
  NativeHoiBody body;
  auto &p = body.parameters;
  p.poses = matrix(c.poses.reshape({T, 165}).index_select(0, idx));
  p.translation = matrix(c.translation.index_select(0, idx));
  p.betas = Eigen::Map<const Eigen::VectorXd>(c.betas.data_ptr<double>(),
                                              c.betas.numel());
  p.gender = "neutral";
  p.flat_hand_mean = true;
  p.fps = o.fps;
  p.floor_z = 0.;
  p.meta.set("dataset", umr::Value::string("humoto"));
  p.meta.set(
      "source",
      umr::Value::string((root / "humoto" / name / (name + ".glb")).string()));
  body.motion = dataset_smplx_motion(p, o.body_models, 256);
  out.body = std::move(body);
  out.metadata.set("body_available", umr::Value::logical(true));
  out.metadata.set("dataset", umr::Value::string("humoto"));
  out.metadata.set("object", umr::Value::string(out.raw_bodies[chosen].name));
  out.metadata.set("arm_ik_to_mano", umr::Value::logical(o.arm_ik_to_mano));
  out.metadata.set("crop",
                   umr::Value::string(o.window ? "window" : "contact_both"));
  out.metadata.set(
      "raw_body_poses",
      umr::Value::string("all sampled frames; index with source_frames"));
  out.metadata.set("hand_template", umr::Value::string("humoto_betas"));
  return out;
}
} // namespace htmr::emr::hoi
