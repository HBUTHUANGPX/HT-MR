#include "hoi_humoto_input.hpp"
#include "emr/dexterous/geometry_backend.hpp"
#include "emr/dexterous/hand_mirror.hpp"
#include "hoi_reports.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace htmr::emr::hoi {
// Existing dataset adapter uses the reference's ambient ATen SMPL-X profile.
HumanMotion dataset_smplx_motion(const SmplxParams &,
                                 const std::filesystem::path &, int);
} // namespace htmr::emr::hoi
namespace htmr::emr::eval::hoi_eval {
namespace {
using M = hoi::ManoMatrix;
using V = Eigen::Vector3d;
void need(bool ok, const std::string &message) {
  if (!ok)
    throw std::invalid_argument("HUMOTO converted input: " + message);
}
const umr::Array &field(const umr::Cache &c, const std::string &key) {
  for (const auto &[k, a] : c)
    if (k == key)
      return a;
  throw std::invalid_argument("HUMOTO converted input missing " + key);
}
at::Tensor tensor(const umr::Cache &c, const std::string &key) {
  auto t = umr::array_tensor(field(c, key)).to(at::kDouble).contiguous();
  need(at::isfinite(t).all().item<bool>(), key + " contains nonfinite values");
  return t;
}
double scalar(const umr::Cache &c, const std::string &key) {
  auto t = tensor(c, key);
  need(t.numel() == 1, key + " must be scalar");
  return t.item<double>();
}
M matrix(const at::Tensor &t) {
  auto a = t.to(at::kDouble).contiguous();
  need(a.dim() == 2, "expected matrix");
  return Eigen::Map<const M>(a.data_ptr<double>(), a.size(0), a.size(1));
}
M frames(const umr::Cache &c, const std::string &key, int64_t first,
         int64_t last, int width, int64_t total) {
  auto t = tensor(c, key);
  need(t.dim() >= 1 && t.size(0) == total && t.numel() == total * width,
       key + " dimensions");
  return matrix(t.reshape({total, width}).slice(0, first, last));
}
std::string text(const umr::Array &a) { return umr::unicode_scalar_text(a); }
std::vector<std::string> strings(const umr::Array &raw) {
  auto a = umr::contiguous_array(raw);
  need(a.shape.size() == 1, "object_names must be a vector");
  std::vector<std::string> out;
  for (size_t i = 0; i < a.shape[0]; ++i) {
    auto v = a;
    v.shape = {};
    v.strides = {};
    v.data = a.data + i * a.itemsize;
    v.nbytes = a.itemsize;
    out.push_back(text(v));
  }
  return out;
}
std::filesystem::path mano_path(const std::filesystem::path &root, bool left) {
  if (!left && std::filesystem::is_regular_file(root))
    return root;
  auto dir = std::filesystem::is_directory(root) ? root : root.parent_path();
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto p =
          dir / sub / (std::string(left ? "MANO_LEFT" : "MANO_RIGHT") + ext);
      if (std::filesystem::is_regular_file(p))
        return p;
    }
  throw std::invalid_argument("HUMOTO MANO model absent: " + root.string());
}
void reflect(hoi::NativeManoSequence &s) {
  for (auto &f : s.vertices)
    for (auto &v : f)
      v.x() = -v.x();
  for (auto &f : s.keypoints)
    for (auto &v : f)
      v.x() = -v.x();
  // _unmirror_hand reverses triangle winding when reflecting the left hand.
  for (auto &f : s.faces)
    std::swap(f[0], f[2]);
  s.right = false;
}
void trim_human(NativeHumanHandInput &h, size_t n) {
  h.motion.positions.resize(n * h.motion.joint_names.size());
  h.motion.rotations.resize(n * h.motion.joint_names.size());
  h.surface.vertices.resize(n);
  if (!h.surface.normals.empty())
    h.surface.normals.resize(n);
}
void trim_dex(DexterousBenchInput &d, size_t n) {
  const bool truncated = n < d.grading_anchors.size();
  trim_human(d.scene.human, n);
  trim_human(d.grading_human, n);
  for (auto &b : d.scene.contact.bodies)
    b.poses.resize(n);
  d.grading_anchors.resize(n);
  // bench.cut_clip constructs ContactAnchors again only when it truncates;
  // __post_init__ zeros inactive values and renormalizes active directions.
  if (truncated)
    for (auto &frame : d.grading_anchors)
      for (auto &a : frame) {
        if (!a.active) {
          a = {};
          continue;
        }
        const double length = a.direction.norm();
        need(std::isfinite(length) && length >= 1e-9,
             "active anchor direction missing");
        a.direction /= std::max(length, 1e-12);
      }
  if (d.scene.contact.anchors)
    d.scene.contact.anchors = d.grading_anchors;
  if (d.mano_input) {
    auto &p = d.mano_input->parameters;
    p.global_orient.conservativeResize(n, 3);
    p.hand_pose.conservativeResize(n, 45);
    p.translation.conservativeResize(n, 3);
  }
}
struct Object {
  std::string name;
  HandObjectBody body;
};
} // namespace
HoiMetricInput load_humoto_metric_input(const std::string &sequence,
                                        const HumotoMetricInputOptions &o) {
  need(std::isfinite(o.contact_pad_s) && o.contact_pad_s >= 0,
       "invalid contact padding");
  need(!o.max_frames || *o.max_frames > 0, "max_frames must be positive");
  const auto slash = sequence.find('/');
  const auto name = sequence.substr(0, slash);
  const auto wanted =
      slash == std::string::npos ? std::string() : sequence.substr(slash + 1);
  need(!name.empty() && name != "." && name != ".." &&
           name.find('\\') == std::string::npos,
       "invalid sequence name");
  const auto path = o.converted_root / (name + ".npz");
  need(std::filesystem::is_regular_file(path),
       "clip is not converted: " + path.string());
  auto c = umr::load_cache(path);
  const double fps = scalar(c, "fps");
  need(fps > 0, "fps must be positive");
  auto poses = tensor(c, "poses");
  need(poses.dim() >= 2 && poses.size(0) > 0 &&
           poses.numel() == poses.size(0) * 165,
       "poses dimensions");
  const int64_t total = poses.size(0);
  int64_t first = o.window ? std::max<int64_t>(0, o.window->first) : 0,
          last = o.window ? std::min<int64_t>(total, o.window->second) : total;
  need(last > first, "empty window");
  const int64_t source_first = first;
  auto names = strings(field(c, "object_names"));
  need(!names.empty(), "no object");
  auto verts = tensor(c, "object_vertices"), faces_ = tensor(c, "object_faces"),
       vo = tensor(c, "object_vertex_offsets"),
       fo = tensor(c, "object_face_offsets"), op = tensor(c, "object_poses");
  need(verts.dim() == 2 && verts.size(1) == 3 && faces_.dim() == 2 &&
           faces_.size(1) == 3,
       "object geometry dimensions");
  need(vo.dim() == 1 && fo.dim() == 1 &&
           vo.numel() == int64_t(names.size() + 1) && fo.numel() == vo.numel(),
       "object offsets dimensions");
  need(op.sizes() == at::IntArrayRef({total, int64_t(names.size()), 4, 4}),
       "object poses dimensions");
  std::vector<Object> objects;
  for (size_t k = 0; k < names.size(); ++k) {
    need(std::find(names.begin(), names.begin() + k, names[k]) ==
             names.begin() + k,
         "duplicate object name");
    auto offset = [&](const at::Tensor &a, size_t i, int64_t bound) {
      double v = a.data_ptr<double>()[i];
      need(v >= 0 && v <= bound && v == std::floor(v), "invalid object offset");
      return int64_t(v);
    };
    int64_t va = offset(vo, k, verts.size(0)),
            vb = offset(vo, k + 1, verts.size(0)),
            fa = offset(fo, k, faces_.size(0)),
            fb = offset(fo, k + 1, faces_.size(0));
    need(vb > va && fb > fa, "empty or reversed object geometry");
    Object ob;
    ob.name = names[k];
    for (int64_t i = va; i < vb; ++i)
      ob.body.mesh.vertices.emplace_back(verts.data_ptr<double>() + 3 * i);
    for (int64_t i = fa; i < fb; ++i) {
      Eigen::Vector3i f;
      for (int j = 0; j < 3; ++j) {
        double v = faces_.data_ptr<double>()[3 * i + j];
        need(v >= 0 && v < vb - va && v == std::floor(v),
             "object-local face index");
        f[j] = int(v);
      }
      ob.body.mesh.faces.push_back(f);
    }
    for (int64_t t = 0; t < total; ++t) {
      Pose p;
      for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
          p(i, j) =
              op.data_ptr<double>()[((t * names.size() + k) * 4 + i) * 4 + j];
      ob.body.poses.push_back(p);
    }
    objects.push_back(std::move(ob));
  }
  HoiMetricInput out;
  out.cache_root = o.cache_root;
  out.part_names = {"object"};
  out.tags = {"rigid"};
  auto &in = out.input;
  std::array<hoi::NativeManoSequence, 2> canonical;
  auto betas = tensor(c, "mano_betas");
  need(betas.numel() == 10, "mano_betas dimensions");
  M b = matrix(betas.reshape({1, 10}));
  const auto right = mano_path(o.mano_models, false),
             left = mano_path(o.mano_models, true);
  for (int s = 0; s < 2; ++s) {
    const std::string side = s ? "left" : "right";
    hoi::ManoOptions shape_options;
    shape_options.precision = hoi::ManoPrecision::Float64;
    shape_options.right = !s;
    shape_options.flat_hand_mean = true;
    hoi::NativeManoModel shape(s ? left : right, shape_options);
    auto original = shape.shaped_template(b);
    auto tmpl = original;
    if (s)
      tmpl.col(0) = -tmpl.col(0);
    in.mano_templates[s] = tmpl;
    in.mano_models[s] = right;
    in.hand_template[s] = s ? "humoto_betas (mirrored)" : "humoto_betas";
    auto &p = in.mano_inputs[s];
    p.global_orient = frames(c, "mano_" + side + "_rot", first, last, 3, total);
    p.hand_pose = frames(c, "mano_" + side + "_pose", first, last, 45, total);
    p.translation = frames(c, "mano_" + side + "_trans", first, last, 3, total);
    if (s) {
      for (int j = 1; j < 3; ++j)
        p.global_orient.col(j) = -p.global_orient.col(j);
      for (int j = 0; j < 45; ++j)
        if (j % 3)
          p.hand_pose.col(j) = -p.hand_pose.col(j);
      p.translation.col(0) = -p.translation.col(0);
      p.translation.rowwise() +=
          hoi::mano_mirror_translation_offset(right, left, original)
              .transpose();
    }
    hoi::ManoOptions options;
    options.flat_hand_mean = true;
    options.template_vertices = tmpl;
    hoi::NativeManoModel model(right, options);
    canonical[s] = model.forward(p);
    in.rest_hands[s] = model.flat_rest();
    in.hands[s] = canonical[s];
    if (s)
      reflect(in.hands[s]);
  }
  using Near = std::array<std::vector<unsigned char>, 2>;
  std::vector<Near> near(objects.size());
  size_t chosen = 0;
  int64_t best = -1;
  bool found = wanted.empty();
  for (size_t k = 0; k < objects.size(); ++k) {
    for (auto &v : near[k])
      v.assign(last - first, 0);
    int64_t count = 0;
    for (int64_t t = first; t < last; ++t) {
      const auto &p = objects[k].body.poses[t];
      for (int s = 0; s < 2; ++s) {
        for (const auto &v : in.hands[s].vertices[t - first]) {
          V local = geometry_backend::rotate(p, v - p.block<3, 1>(0, 3), true);
          for (const auto &w : objects[k].body.mesh.vertices)
            if ((local - w).squaredNorm() < .010 * .010) {
              near[k][s][t - first] = 1;
              break;
            }
          if (near[k][s][t - first])
            break;
        }
      }
      count += near[k][0][t - first] || near[k][1][t - first];
    }
    if (!wanted.empty()) {
      if (objects[k].name == wanted) {
        chosen = k;
        found = true;
      }
    } else if (count > best) {
      best = count;
      chosen = k;
    }
  }
  need(found, "selected object absent: " + wanted);
  if (!o.window) {
    int64_t a = last, z = -1;
    for (int64_t t = first; t < last; ++t)
      if (near[chosen][0][t - first] || near[chosen][1][t - first]) {
        a = std::min(a, t);
        z = t;
      }
    double pad = std::nearbyint(o.contact_pad_s * fps);
    need(std::isfinite(pad) &&
             pad < double(std::numeric_limits<int64_t>::max() - total),
         "padding overflow");
    if (z >= 0) {
      first = std::max(first, a - int64_t(pad));
      last = std::min(last, z + 1 + int64_t(pad));
    }
  }
  const size_t crop_frames = last - first,
               n = o.max_frames ? std::min(crop_frames, *o.max_frames)
                                : crop_frames;
  in.object.fps = fps;
  in.object_mesh.vertices = objects[chosen].body.mesh.vertices;
  in.object_mesh.faces = objects[chosen].body.mesh.faces;
  in.object.object_poses.assign(objects[chosen].body.poses.begin() + first,
                                objects[chosen].body.poses.begin() + first + n);
  in.object.parts.push_back({in.object_mesh.vertices, in.object.object_poses});
  in.source_frames.resize(n);
  std::iota(in.source_frames.begin(), in.source_frames.end(), first);
  Json metadata = {
      {"clip", "humoto_" + name + (wanted.empty() ? "" : "_" + wanted)},
      {"dataset", "humoto"},
      {"sequence", sequence},
      {"humoto_name", name},
      {"object", objects[chosen].name},
      {"other_objects", Json::array()},
      {"fps", fps},
      {"source_fps", scalar(c, "source_fps")},
      {"converted_fps", fps},
      {"source_frames", in.source_frames},
      {"crop", o.window ? "window" : "contact_both"},
      {"window_src", o.window ? Json::array({o.window->first, o.window->second})
                              : Json(nullptr)},
      {"contact_pad_s", o.contact_pad_s},
      {"hand_template", "humoto_betas"},
      {"object_mesh", "humoto_smplx/" + name + ".npz:" + objects[chosen].name},
      {"table_mesh", nullptr},
      {"articulated", false},
      {"anchor_frames", Json::object()},
      {"near_frames_1cm", Json::object()}};
  for (size_t k = 0; k < objects.size(); ++k)
    if (k != chosen)
      metadata["other_objects"].push_back(objects[k].name);
  auto conversion = Json::parse(text(field(c, "meta")));
  metadata["conversion"] = Json::object();
  for (auto key : {"tool", "version", "arm_ik_to_mano", "source"})
    metadata["conversion"][key] =
        conversion.contains(key) ? conversion[key] : Json(nullptr);
  bool open = false;
  for (int s = 0; s < 2; ++s) {
    const std::string side = s ? "left" : "right";
    const int64_t offset = first - source_first;
    auto &hand = canonical[s];
    hand.vertices =
        std::vector<hoi::Points>(hand.vertices.begin() + offset,
                                 hand.vertices.begin() + offset + crop_frames);
    hand.keypoints = std::vector<std::array<V, 21>>(
        hand.keypoints.begin() + offset,
        hand.keypoints.begin() + offset + crop_frames);
    auto &params = in.mano_inputs[s];
    params.global_orient =
        params.global_orient.middleRows(offset, crop_frames).eval();
    params.hand_pose = params.hand_pose.middleRows(offset, crop_frames).eval();
    params.translation =
        params.translation.middleRows(offset, crop_frames).eval();
    DexterousBenchInput dex;
    dex.scene.human = mano_hand_input(hand, in.rest_hands[s], fps);
    dex.grading_human = dex.scene.human;
    dex.scene.contact.kind = HandContactKind::Proximity;
    dex.scene.contact.threshold = .0045;
    auto body = objects[chosen].body;
    body.poses = std::vector<Pose>(body.poses.begin() + first,
                                   body.poses.begin() + last);
    dex.scene.contact.bodies = {body};
    if (s)
      dex.scene.contact = mirror_hand_contacts(dex.scene.contact);
    auto human =
        prepare_human_hand(dex.scene.human.motion, dex.scene.human.surface,
                           dex.scene.human.mapping, "right");
    auto weights = hand_proximity_contact(human.surface.vertices,
                                          dex.scene.contact.bodies, .0045)
                       .weights;
    HandContactPipeline pipeline;
    pipeline.episode_metadata = true;
    dex.grading_anchors = hand_anchors_from_weights(
        human, weights, HandContactKind::Proximity, pipeline);
    dex.scene.contact.anchors = dex.grading_anchors;
    auto solid = build_hoi_scoring_solid(dex.scene.contact.bodies[0].mesh);
    double ratio =
        double(solid.cavity_voxels) / std::max(size_t(1), solid.solid_voxels);
    if (ratio >= 1.) {
      dex.metric_solids.push_back(std::move(solid));
    } else
      dex.metric_solids.push_back(std::nullopt);
    // load_humoto_hoi takes ep_r.meta, not the union of the two independently
    // voxelized hand scenes. Preserve each side's own dexterous solid below.
    if (s == 0)
      open = ratio >= 1.;
    dex.mano_input = DexterousBenchManoInput{right, in.mano_templates[s],
                                             params, in.rest_hands[s]};
    dex.name = sequence + (s ? "_left" : "");
    dex.label = dex.name;
    std::replace(dex.label.begin(), dex.label.end(), '/', '_');
    dex.metadata = to_value(Json{{"dataset", "humoto"},
                                 {"sequence", sequence},
                                 {"source_frames", in.source_frames},
                                 {"object", objects[chosen].name},
                                 {"hand", side},
                                 {"mirrored", s ? Json("x") : Json(nullptr)},
                                 {"hand_template", in.hand_template[s]},
                                 {"anchor_extraction_frames", crop_frames},
                                 {"anchor_cache_hit", false},
                                 {"object_open_cavity", ratio >= 1.},
                                 {"object_cavity_ratio", ratio},
                                 {"pen_fill", "cavity"}});
    trim_dex(dex, n);
    out.dexterous[s] = std::move(dex);
    hand.vertices.resize(n);
    hand.keypoints.resize(n);
    in.hands[s] = std::move(hand);
    if (s)
      reflect(in.hands[s]);
    params.global_orient.conservativeResize(n, 3);
    params.hand_pose.conservativeResize(n, 45);
    params.translation.conservativeResize(n, 3);
    in.label_frames[s] =
        anchor_contact_frames(out.dexterous[s]->grading_anchors);
    metadata["anchor_frames"][side] =
        std::count(in.label_frames[s].begin(), in.label_frames[s].end(), 1);
    metadata["near_frames_1cm"][side] =
        std::count(near[chosen][s].begin() + offset,
                   near[chosen][s].begin() + offset + n, 1);
  }
  metadata["object_open_cavity"] = open;
  in.meta = to_value(metadata);
  auto &p = in.body_params;
  p.poses = frames(c, "poses", first, first + n, 165, total);
  p.translation = frames(c, "trans", first, first + n, 3, total);
  auto beta = tensor(c, "betas");
  need(beta.numel() > 0, "empty betas");
  p.betas =
      Eigen::Map<const Eigen::VectorXd>(beta.data_ptr<double>(), beta.numel());
  p.gender = text(field(c, "gender"));
  p.fps = fps;
  p.flat_hand_mean = scalar(c, "flat_hand_mean") != 0;
  p.floor_z = scalar(c, "floor_z");
  p.meta = to_value(
      Json{{"format", "humoto"},
           {"dataset", "humoto"},
           {"source", "datasets/hoi/humoto_smplx/" + name + ".npz"},
           {"source_root", "data"},
           {"source_fps", fps},
           {"source_frames", Json::array({first, first + int64_t(n)})}});
  in.body = hoi::dataset_smplx_motion(p, o.body_models, 2048);
  return out;
}
} // namespace htmr::emr::eval::hoi_eval
