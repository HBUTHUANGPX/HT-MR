#include "dataset_inputs.hpp"
#include "umr/smplx.hpp"
#include <fstream>
#include <numeric>
#include <regex>
namespace htmr::emr::hoi {
HumanMotion dataset_smplx_motion(const SmplxParams &,
                                 const std::filesystem::path &, int);
namespace {
using P = umr::Pickle;
P need(const P &p, const std::string &k) {
  auto v = p ? p->find(k) : P{};
  if (!v)
    throw std::invalid_argument("ARCTIC missing " + k);
  return v;
}
P dictionary(const std::filesystem::path &path) {
  auto a = umr::read_npy(path);
  if (a.dtype.find('O') == std::string::npos)
    throw std::invalid_argument("ARCTIC expected dictionary NPY");
  auto p = umr::decode_pickle({a.data, a.data + a.nbytes});
  if (p->items.size() == 1)
    p = p->items[0];
  if (p->kind != umr::PickleValue::Kind::Dict)
    throw std::invalid_argument("ARCTIC malformed dictionary");
  return p;
}
at::Tensor array(const P &p) {
  if (!p || !p->array)
    throw std::invalid_argument("ARCTIC expected array");
  return umr::array_tensor(*p->array);
}
ManoMatrix matrix(at::Tensor t) {
  t = t.to(at::kDouble).contiguous();
  if (t.dim() != 2)
    throw std::invalid_argument("ARCTIC matrix dimensions");
  return Eigen::Map<ManoMatrix>(t.data_ptr<double>(), t.size(0), t.size(1));
}
ManoMatrix selected(const P &p, const std::vector<int64_t> &ids, int width) {
  auto a = array(p);
  if (a.dim() < 1 || a.numel() != a.size(0) * width)
    throw std::invalid_argument("ARCTIC array dimensions");
  for (auto i : ids)
    if (i < 0 || i >= a.size(0))
      throw std::invalid_argument("ARCTIC source frame outside annotation");
  auto idx = at::from_blob(const_cast<int64_t *>(ids.data()),
                           {int64_t(ids.size())}, at::kLong);
  return matrix(a.reshape({-1, width}).index_select(0, idx));
}
std::filesystem::path model_path(const std::filesystem::path &root, bool left) {
  auto folder = std::filesystem::is_directory(root) ? root : root.parent_path();
  if (!left && std::filesystem::is_regular_file(root))
    return root;
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto p =
          folder / sub / (std::string(left ? "MANO_LEFT" : "MANO_RIGHT") + ext);
      if (std::filesystem::is_regular_file(p))
        return p;
    }
  throw std::invalid_argument("ARCTIC MANO model absent: " + root.string());
}
ManoMatrix hand_mean(const std::filesystem::path &p) {
  at::Tensor mean;
  if (p.extension() == ".pkl")
    mean = array(need(umr::read_pickle(p), "hands_mean"));
  else
    for (auto &[k, a] : umr::load_cache_fields(p, {"hands_mean"}))
      if (k == "hands_mean")
        mean = umr::array_tensor(a);
  if (!mean.defined() || mean.numel() != 45)
    throw std::invalid_argument("ARCTIC model hands_mean");
  return matrix(mean.to(at::kFloat).to(at::kDouble).reshape({1, 45}));
}
void mirror(Points &v) {
  for (auto &p : v) {
    Vec3 out;
    for (int d = 0; d < 3; ++d) {
      double x = 0;
      for (int k = 0; k < 3; ++k)
        x = std::fma(p[k], k == d ? (d == 0 ? -1. : 1.) : 0., x);
      out[d] = x;
    }
    p = out;
  }
}
umr::Value json(const std::filesystem::path &p) {
  std::ifstream f(p);
  if (!f)
    throw std::invalid_argument("ARCTIC cannot read " + p.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
}
std::string checked_sequence(std::string seq) {
  const std::string suffix = ".mano.npy";
  if (seq.ends_with(suffix))
    seq.resize(seq.size() - suffix.size());
  if (!std::regex_match(
          seq, std::regex(R"(^s\d+/[a-z]+_(use|grab)_\d+(?:_retake\d*)?$)")))
    throw std::invalid_argument("ARCTIC invalid sequence");
  return seq;
}
} // namespace
std::array<NativeHoiHand, 2>
arctic_raw_hands(const std::filesystem::path &file,
                 const std::filesystem::path &models,
                 const std::vector<int64_t> &ids,
                 std::optional<int> hand_side) {
  if (ids.empty())
    throw std::invalid_argument("ARCTIC empty hand frame selection");
  auto data = dictionary(file);
  std::array<NativeHoiHand, 2> out;
  if (hand_side && (*hand_side < 0 || *hand_side > 1))
    throw std::invalid_argument("ARCTIC invalid hand selection");
  auto right = model_path(models, false);
  auto left = !hand_side || *hand_side == 1 ? model_path(models, true) : std::filesystem::path{};
  for (int side = 0; side < 2; ++side) {
    if (hand_side && *hand_side != side) continue;
    auto &h = out[side];
    h.raw = need(data, side ? "left" : "right");
    h.model = right;
    h.reposing_mirrored = side;
    h.template_name = side ? "arctic_betas (mirrored)" : "arctic_betas";
    ManoOptions shape_opts;
    shape_opts.right = !side;
    shape_opts.flat_hand_mean = false;
    NativeManoModel source(side ? left : right, shape_opts);
    auto beta = matrix(array(need(h.raw, "shape")).reshape({1, 10}));
    auto original_template = source.shaped_template(beta);
    h.template_vertices = original_template;
    if (side)
      h.template_vertices.col(0) = -h.template_vertices.col(0);
    auto &p = h.reposing;
    p.global_orient = selected(need(h.raw, "rot"), ids, 3);
    p.hand_pose = selected(need(h.raw, "pose"), ids, 45);
    p.translation = selected(need(h.raw, "trans"), ids, 3);
    p.hand_pose.rowwise() += hand_mean(side ? left : right).row(0);
    if (side) {
      p.global_orient.col(1) = -p.global_orient.col(1);
      p.global_orient.col(2) = -p.global_orient.col(2);
      for (int d = 0; d < 45; ++d)
        if (d % 3)
          p.hand_pose.col(d) = -p.hand_pose.col(d);
      const Vec3 offset =
          mano_mirror_translation_offset(right, left, original_template);
      for (int64_t t = 0; t < p.translation.rows(); ++t) {
        Points v{p.translation.row(t).transpose()};
        mirror(v);
        p.translation.row(t) = (v[0] + offset).transpose();
      }
    }
    ManoOptions adapter_opts;
    adapter_opts.flat_hand_mean = true;
    adapter_opts.template_vertices = h.template_vertices;
    NativeManoModel adapter(right, adapter_opts);
    h.world = adapter.forward(p);
    h.rest = adapter.flat_rest();
    if (side) {
      for (auto &v : h.world.vertices)
        mirror(v);
      for (auto &kp : h.world.keypoints) {
        Points v(kp.begin(), kp.end());
        mirror(v);
        std::copy(v.begin(), v.end(), kp.begin());
      }
      // The public world and rest geometry are both unmirrored left-hand data.
      // Reverse winding when reflecting so outward normals remain outward.
      for (auto &f : h.world.faces) std::swap(f[0], f[2]);
      mirror(h.rest.vertices);
      for (auto &kp : h.rest.keypoints) kp[0] = -kp[0];
      for (auto &f : h.rest.faces) std::swap(f[0], f[2]);
      h.world.right = false;
    }
  }
  return out;
}
} // namespace htmr::emr::hoi
namespace htmr::emr::hoi {

NativeHoiInput load_arctic_hoi_input(const std::filesystem::path &root,
                                     const std::string &input,
                                     const NativeHoiInputOptions &o) {
  if (!std::isfinite(o.contact_pad_s) || o.contact_pad_s < 0 ||
      !std::isfinite(o.crop_threshold) || o.crop_threshold <= 0 ||
      o.max_frames == 0)
    throw std::invalid_argument("ARCTIC invalid crop options");
  if ((o.crop != "contact" && o.crop != "none") ||
      (o.contact_hands != "right" && o.contact_hands != "left" && o.contact_hands != "both"))
    throw std::invalid_argument("ARCTIC invalid hand/crop selection");
  const auto seq = checked_sequence(input);
  auto slash = seq.find('/'), under = seq.find('_', slash);
  const auto subject = seq.substr(0, slash),
             name = seq.substr(slash + 1, under - slash - 1);
  const auto prefix = root / "raw_seqs" / seq;
  const auto params =
      matrix(umr::array_tensor(umr::read_npy(prefix.string() + ".object.npy")));
  auto poses = arctic_object_body_poses(params);
  auto mesh =
      load_raw_mesh(root / "meta/object_vtemplates" / name / "mesh.obj");
  for (auto &v : mesh.vertices)
    v /= 1000.;
  auto labels = json(root / "meta/object_vtemplates" / name / "parts.json");
  if (labels.kind != umr::Value::Kind::Array)
    throw std::invalid_argument("ARCTIC object parts must be array");
  std::vector<int64_t> part_labels;
  for (auto &v : labels.items) {
    if (v.kind != umr::Value::Kind::Integer)
      throw std::invalid_argument("ARCTIC object label must be integer");
    part_labels.push_back(std::stoll(v.text));
  }
  auto parts = arctic_object_mesh_parts(mesh, part_labels);
  const auto hands_file = std::filesystem::path(prefix.string() + ".mano.npy");
  auto raw = dictionary(hands_file);
  for (auto side : {"right", "left"})
    if (array(need(need(raw, side), "rot")).size(0) != params.rows())
      throw std::invalid_argument("ARCTIC hand/object frame count mismatch");
  int64_t start = o.window ? std::max<int64_t>(0, o.window->first) : 0,
          stop = o.window ? std::min<int64_t>(params.rows(), o.window->second)
                          : params.rows();
  if (start >= stop)
    throw std::invalid_argument("ARCTIC empty source window");
  std::array<std::vector<unsigned char>, 2> near;
  if (o.crop == "contact" && (!o.window || o.crop_with_window)) {
    std::vector<int64_t> all(size_t(stop - start));
    std::iota(all.begin(), all.end(), start);
    auto crop_side = o.contact_hands == "both" ? std::optional<int>{} :
        std::optional<int>{o.contact_hands == "left" ? 1 : 0};
    auto hands = arctic_raw_hands(hands_file, o.mano_models, all, crop_side);
    for (auto &v : near)
      v.resize(size_t(params.rows()), 0);
    int64_t first = stop, last = -1;
    // Original crop queries every hand vertex against every posed part vertex.
    // Keep source coordinates and strict KDTree distance_upper_bound semantics.
    for (int64_t t = start; t < stop; ++t) {
      Points world;
      for (int b = 0; b < 2; ++b)
        for (auto &v : parts[b].vertices) {
          Vec3 q;
          for (int d = 0; d < 3; ++d) {
            double x = 0;
            for (int k = 0; k < 3; ++k)
              x = std::fma(v[k], poses[b][t](d, k), x);
            q[d] = x + poses[b][t](d, 3);
          }
          world.push_back(q);
        }
      for (int side = 0; side < 2; ++side) {
        if (crop_side && *crop_side != side) continue;
        for (auto &v : hands[side].world.vertices[t - start]) {
          for (auto &q : world) {
            Vec3 d = v - q;
            double squared = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
            if (squared < o.crop_threshold * o.crop_threshold) {
              near[side][t] = 1;
              break;
            }
          }
          if (near[side][t])
            break;
        }
      }
      if (near[0][t] || near[1][t]) {
        first = std::min(first, t);
        last = t;
      }
    }
    double pad = std::nearbyint(o.contact_pad_s * 30.);
    if (!std::isfinite(pad) || pad > double(INT64_MAX - params.rows()))
      throw std::invalid_argument("ARCTIC crop padding overflow");
    if (last >= 0) {
      start = std::max<int64_t>(start, first - int64_t(pad));
      stop = std::min<int64_t>(stop, last + 1 + int64_t(pad));
    }
  }
  NativeHoiInput out;
  out.dataset = "arctic";
  out.sequence = seq;
  out.fps = o.fps;
  out.source_fps = 30.;
  out.source_frames =
      dataset_source_frames(params.rows(), 30., o.fps, start, stop);
  if (o.max_frames && out.source_frames.size() > *o.max_frames)
    out.source_frames.resize(*o.max_frames);
  for (auto t : out.source_frames)
    out.source_times.push_back(double(t) / 30.);
  out.hands = arctic_raw_hands(hands_file, o.mano_models, out.source_frames, o.hand_side);
  out.raw_annotation = raw;
  out.object_mesh = mesh;
  out.object.fps = o.fps;
  out.selected_bodies = {0, 1};
  out.articulation.resize(out.source_frames.size(), 1);
  for (int side = 0; side < 2; ++side) {
    NativeHoiRawBody body;
    body.name = side ? "top" : "bottom";
    body.mesh = parts[side];
    if (side)
      body.parent = 0;
    for (auto t : out.source_frames)
      body.poses.push_back(poses[side][t]);
    out.object.parts.push_back({body.mesh.vertices, body.poses});
    out.raw_bodies.push_back(std::move(body));
    for (auto t : out.source_frames)
      if (!near[side].empty())
        out.contacts[side].crop_proximity.push_back(near[side][t]);
  }
  for (size_t i = 0; i < out.source_frames.size(); ++i) {
    out.object.object_poses.push_back(poses[0][out.source_frames[i]]);
    out.articulation(i, 0) = params(out.source_frames[i], 0);
  }
  if (o.load_body) {
  auto data = dictionary(prefix.string() + ".smplx.npy");
  NativeHoiBody body;
  auto &p = body.parameters;
  p.poses.resize(out.source_frames.size(), 165);
  int column = 0;
  for (auto [key, width] :
       std::vector<std::pair<std::string, int>>{{"global_orient", 3},
                                                {"body_pose", 63},
                                                {"jaw_pose", 3},
                                                {"leye_pose", 3},
                                                {"reye_pose", 3},
                                                {"left_hand_pose", 45},
                                                {"right_hand_pose", 45}}) {
    p.poses.middleCols(column, width) =
        selected(need(data, key), out.source_frames, width);
    column += width;
  }
  p.translation = selected(need(data, "transl"), out.source_frames, 3);
  p.fps = o.fps;
  p.flat_hand_mean = true;
  p.floor_z = 0.;
  auto misc = json(root / "meta/misc.json");
  auto subject_meta = misc.find(subject);
  auto gender = subject_meta ? subject_meta->find("gender") : nullptr;
  if (!gender || gender->kind != umr::Value::Kind::String)
    throw std::invalid_argument("ARCTIC subject gender absent");
  p.gender = gender->text;
  auto vertices = load_raw_mesh_vertices(root / "meta/subject_vtemplates" /
                                         (subject + ".obj"));
  ManoMatrix vt(vertices.size(), 3);
  for (size_t i = 0; i < vertices.size(); ++i)
    vt.row(i) = vertices[i].transpose();
  p.template_vertices = umr::tensor_array(
      at::from_blob(vt.data(), {vt.rows(), 3}, at::kDouble).clone());
  p.meta.set("format", umr::Value::string("arctic"));
  p.meta.set("source", umr::Value::string("raw_seqs/" + seq + ".smplx.npy"));
  body.motion = dataset_smplx_motion(p, o.body_models, 2048);
  out.body = std::move(body);
  }
  out.metadata.set("dataset", umr::Value::string("arctic"));
  out.metadata.set("sequence", umr::Value::string(seq));
  out.metadata.set("subject", umr::Value::string(subject));
  out.metadata.set("object", umr::Value::string(name));
  if (!o.load_body)
    out.metadata.set("source_num_frames", umr::Value::integer(std::to_string(params.rows())));
  out.metadata.set("articulated", umr::Value::logical(true));
  out.metadata.set("articulation_axis",
                   umr::Value::string("base part -z through its origin"));
  return out;
}

} // namespace htmr::emr::hoi
