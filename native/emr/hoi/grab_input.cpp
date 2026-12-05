#include "grab_input.hpp"
#include "object_motion.hpp"
#include "umr/pickle.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <cstdlib>
#include <numeric>
namespace htmr::emr::hoi {
namespace {
using P = umr::Pickle;
P need(const P &p, const std::string &key) {
  auto x = p->find(key);
  if (!x)
    throw std::invalid_argument("GRAB missing " + key);
  return x;
}
P dictionary(const umr::Array &a, bool optional = false) {
  if (a.dtype.size() < 2 || a.dtype[1] != 'O') {
    if (optional)
      return {};
    throw std::invalid_argument("GRAB expected nested dictionary");
  }
  auto p = umr::decode_pickle({a.data, a.data + a.nbytes});
  if (p->items.size() == 1)
    p = p->items[0];
  if (p->kind != umr::PickleValue::Kind::Dict) {
    if (optional)
      return {};
    throw std::invalid_argument("GRAB invalid dictionary");
  }
  return p;
}
const umr::Array *field(const umr::Cache &c, const std::string &k) {
  for (auto &[key, a] : c)
    if (key == k)
      return &a;
  return nullptr;
}
P dict(const umr::Cache &c, const std::string &k) {
  auto *a = field(c, k);
  if (!a)
    throw std::invalid_argument("GRAB missing " + k);
  return dictionary(*a);
}
at::Tensor array(const P &p) {
  if (!p->array)
    throw std::invalid_argument("GRAB expected array");
  return umr::array_tensor(*p->array);
}
std::string str(const P &p) {
  if (p->kind == umr::PickleValue::Kind::String)
    return p->text;
  if (p->array)
    return umr::unicode_scalar_text(*p->array);
  throw std::invalid_argument("GRAB expected string");
}
std::string relative(std::string p) {
  std::replace(p.begin(), p.end(), '\\', '/');
  return p;
}
std::string text(const umr::Cache &c, const std::string &k,
                 const std::string &fallback) {
  auto *a = field(c, k);
  return a ? umr::unicode_scalar_text(*a) : fallback;
}
bool contact(int64_t id, int side) {
  return side == 0 ? (id == 22 || (id >= 41 && id <= 55))
                   : (id == 21 || (id >= 26 && id <= 40));
}
ManoMatrix matrix(at::Tensor t) {
  t = t.to(at::kDouble).contiguous();
  if (t.dim() != 2)
    throw std::invalid_argument("GRAB matrix shape");
  return Eigen::Map<ManoMatrix>(t.data_ptr<double>(), t.size(0), t.size(1));
}
at::Tensor selected(const P &p, const std::vector<int64_t> &frames, int width) {
  auto t = array(p);
  if (t.numel() % width || t.size(0) <= frames.back())
    throw std::invalid_argument("GRAB frame count/width mismatch");
  t = t.reshape({-1, width});
  auto index = at::from_blob(const_cast<int64_t *>(frames.data()),
                             {int64_t(frames.size())}, at::kLong);
  return t.index_select(0, index);
}
std::vector<Pose> poses(const P &p, const std::vector<int64_t> &frames) {
  auto go = matrix(selected(need(p, "global_orient"), frames, 3));
  auto tr = matrix(selected(need(p, "transl"), frames, 3));
  std::vector<Pose> out(frames.size(), Pose::Identity());
  for (size_t t = 0; t < frames.size(); ++t) {
    out[t].topLeftCorner<3, 3>() =
        rotation_vector_matrix(go.row(t).transpose()).transpose();
    out[t].topRightCorner<3, 1>() = tr.row(t).transpose();
  }
  return out;
}
ManoMatrix vertex_matrix(const Points &v) {
  ManoMatrix m(v.size(), 3);
  for (size_t i = 0; i < v.size(); ++i)
    m.row(i) = v[i];
  return m;
}
std::filesystem::path model_file(std::filesystem::path root, bool left) {
  if (root.empty())
    if (auto *e = std::getenv("EMR_MANO_DIR"))
      root = e;
  if (!std::filesystem::is_directory(root)) {
    if (!left)
      return root;
    root = root.parent_path();
  }
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto p =
          root / sub / (std::string("MANO_") + (left ? "LEFT" : "RIGHT") + ext);
      if (std::filesystem::is_regular_file(p))
        return p;
    }
  throw std::invalid_argument("MANO model missing: " + root.string());
}
void unmirror(Points &v) {
  for (auto &p : v) {
    Vec3 q;
    for (int d = 0; d < 3; ++d) {
      double sum = 0;
      for (int k = 0; k < 3; ++k)
        sum = std::fma(p[k], k == d ? (d == 0 ? -1. : 1.) : 0., sum);
      q[d] = sum;
    }
    p = q;
  }
}
void unmirror(std::array<Vec3, 21> &v) {
  Points p(v.begin(), v.end());
  unmirror(p);
  std::copy(p.begin(), p.end(), v.begin());
}
} // namespace
GrabHoiInput load_grab_hoi_input(const std::filesystem::path &sequence,
                                 const std::filesystem::path &grab_root,
                                 const std::filesystem::path &model_root,
                                 const std::filesystem::path &mano_root,
                                 const GrabInputOptions &opt) {
  auto root = grab_root;
  if (root.empty())
    if (auto *e = std::getenv("EMR_GRAB_DIR"))
      root = e;
  if (!std::filesystem::is_directory(root))
    throw std::invalid_argument("GRAB root missing");
  root = std::filesystem::weakly_canonical(root);
  auto rel = sequence;
  if (rel.extension() != ".npz")
    rel += ".npz";
  if (rel.is_absolute())
    rel = std::filesystem::weakly_canonical(rel).lexically_relative(root);
  for (auto &part : rel)
    if (part == "..")
      throw std::invalid_argument("GRAB sequence leaves root");
  auto data = umr::load_cache(root / rel);
  double src = 120;
  if (auto *a = field(data, "framerate"))
    src = umr::array_tensor(*a).item<double>();
  if (!std::isfinite(src) || src <= 0 || !std::isfinite(opt.fps) ||
      opt.fps <= 0 || !std::isfinite(opt.contact_pad_s) ||
      opt.contact_pad_s < 0)
    throw std::invalid_argument("GRAB fps/padding invalid");
  double ratio = src / opt.fps;
  double rounded = std::nearbyint(ratio);
  if (rounded < 1 || rounded > INT_MAX || std::abs(rounded - ratio) > 1e-6)
    throw std::invalid_argument("GRAB target fps must divide source fps");
  int64_t stride = static_cast<int64_t>(rounded);
  if ((opt.hand_side && (*opt.hand_side < 0 || *opt.hand_side > 1)) ||
      (opt.crop != "contact" && opt.crop != "none") ||
      (opt.contact_hands != "right" && opt.contact_hands != "left" &&
       opt.contact_hands != "both"))
    throw std::invalid_argument("GRAB invalid hand/crop selection");
  auto labels =
      array(need(dict(data, "contact"), "object")).to(at::kLong).contiguous();
  if (labels.dim() != 2)
    throw std::invalid_argument("GRAB labels must be T x V");
  int64_t n =
      array(need(need(dict(data, "rhand"), "params"), "transl")).size(0);
  if (auto *a = field(data, "n_frames"))
    n = umr::array_tensor(*a).item<int64_t>();
  if (n <= 0 || labels.size(0) != n)
    throw std::invalid_argument("GRAB contact frame mismatch");
  int64_t start = 0, stop = n;
  if (opt.window) {
    start = std::max<int64_t>(0, opt.window->first);
    stop = std::min(n, opt.window->second);
  }
  if (opt.crop == "contact" && (!opt.window || opt.crop_with_window)) {
    int64_t first = n, last = -1;
    for (int64_t t = start; t < stop; ++t)
      for (int64_t v = 0; v < labels.size(1); ++v) {
        auto id = labels.data_ptr<int64_t>()[t * labels.size(1) + v];
        if ((opt.contact_hands != "left" && contact(id, 0)) ||
            (opt.contact_hands != "right" && contact(id, 1))) {
          first = std::min(first, t);
          last = t;
          break;
        }
      }
    if (last >= 0) {
      double pad = std::nearbyint(opt.contact_pad_s * src);
      if (pad > double(INT64_MAX - n))
        throw std::invalid_argument("GRAB padding overflow");
      start = std::max<int64_t>(start, first - int64_t(pad));
      stop = std::min<int64_t>(stop, last + 1 + int64_t(pad));
    }
  }
  if (start >= stop)
    throw std::invalid_argument("GRAB empty frame window");
  GrabHoiInput out;
  for (int64_t t = start; t < stop; t += stride)
    out.source_frames.push_back(t);
  if (opt.max_frames) {
    if (*opt.max_frames == 0)
      throw std::invalid_argument("GRAB zero max_frames");
    if (out.source_frames.size() > *opt.max_frames)
      out.source_frames.resize(*opt.max_frames);
  }
  const auto &frames = out.source_frames;
  size_t T = frames.size();
  auto object = dict(data, "object");
  auto objpath = relative(str(need(object, "object_mesh")));
  out.object_mesh = load_raw_mesh(root / objpath);
  out.object.fps = opt.fps;
  out.object.object_poses = poses(need(object, "params"), frames);
  out.object.parts.push_back(
      {out.object_mesh.vertices, out.object.object_poses});
  if (labels.size(1) != int64_t(out.object_mesh.vertices.size()))
    throw std::invalid_argument(
        "GRAB labels do not match original object vertex order/count");
  out.object_contact.resize(T, labels.size(1));
  for (auto &f : out.label_frames)
    f.assign(T, 0);
  for (size_t t = 0; t < T; ++t)
    for (int64_t v = 0; v < labels.size(1); ++v) {
      auto id = labels.data_ptr<int64_t>()[frames[t] * labels.size(1) + v];
      out.object_contact(t, v) = id;
      for (int sd = 0; sd < 2; ++sd)
        out.label_frames[sd][t] |= contact(id, sd);
    }
  if (opt.load_table)
    if (auto *a = field(data, "table")) {
      auto table = dictionary(*a, true);
      if (auto path = table ? table->find("table_mesh") : P{}) {
        auto file = root / relative(str(path));
        if (std::filesystem::is_regular_file(file)) {
          out.table_mesh = load_raw_mesh(file);
          out.object.table = Table{out.table_mesh->vertices,
                                   poses(need(table, "params"), frames)};
          if (!opt.load_body)
            out.meta.set("table_mesh", umr::Value::string(relative(str(path))));
        }
      }
    }
  const auto right_path = model_file(mano_root, false);
  for (int sd = 0; sd < 2; ++sd) {
    if (opt.hand_side && *opt.hand_side != sd) continue;
    auto hand = dict(data, sd ? "lhand" : "rhand");
    auto params = need(hand, "params");
    std::optional<ManoMatrix> subject;
    if (auto vtemp = hand->find("vtemp");
        vtemp && vtemp->kind != umr::PickleValue::Kind::Null) {
      auto name = relative(str(vtemp));
      auto file = root / name;
      if (opt.hand_template != HandTemplate::Mean &&
          std::filesystem::is_regular_file(file)) {
        subject = vertex_matrix(load_raw_mesh_vertices(file));
        out.hand_template[sd] = name;
      }
    }
    if (!subject) {
      if (opt.hand_template == HandTemplate::Subject)
        throw std::invalid_argument(
            "GRAB required subject hand template missing");
      out.hand_template[sd] = "mano_mean";
    }
    ManoOptions mo;
    mo.flat_hand_mean = true;
    // Preserve the frozen HOI extraction profile. The original dexterous
    // ManoAdapter uses the ambient Torch pose-blend context.
    mo.pose_blend_profile = opt.load_body ? ManoPoseBlendProfile::RecordedLocal
                                        : ManoPoseBlendProfile::Ambient;
    mo.template_vertices = subject;
    std::filesystem::path left_path;
    if (sd) {
      left_path = model_file(mano_root, true);
      if (!mo.template_vertices) {
        ManoOptions lo;
        lo.right = false;
        lo.flat_hand_mean = true;
        NativeManoModel left(left_path, lo);
        mo.template_vertices = left.template_vertices();
      }
      mo.template_vertices->col(0) = -mo.template_vertices->col(0);
    }
    NativeManoModel model(right_path, mo);
    out.mano_templates[sd] = model.template_vertices();
    out.mano_models[sd] = right_path;
    auto &input = out.mano_inputs[sd];
    input.global_orient =
        matrix(selected(need(params, "global_orient"), frames, 3));
    input.hand_pose = matrix(selected(need(params, "fullpose"), frames, 45));
    input.translation = matrix(selected(need(params, "transl"), frames, 3));
    if (sd) {
      auto offset =
          mano_mirror_translation_offset(right_path, left_path, subject);
      for (int64_t t = 0; t < input.global_orient.rows(); ++t) {
        input.global_orient(t, 1) *= -1;
        input.global_orient(t, 2) *= -1;
        for (int j = 0; j < 45; ++j)
          if (j % 3)
            input.hand_pose(t, j) *= -1;
        Vec3 tr = input.translation.row(t);
        Points tmp{tr};
        unmirror(tmp);
        input.translation.row(t) = (tmp[0] + offset).transpose();
      }
    }
    out.hands[sd] = model.forward(input);
    out.rest_hands[sd] = model.flat_rest();
    if (sd) {
      out.hands[sd].right = false;
      for (auto &v : out.hands[sd].vertices)
        unmirror(v);
      for (auto &v : out.hands[sd].keypoints)
        unmirror(v);
      for (auto &f : out.hands[sd].faces)
        std::swap(f[0], f[2]);
      unmirror(out.rest_hands[sd].vertices);
      unmirror(out.rest_hands[sd].keypoints);
      for (auto &f : out.rest_hands[sd].faces)
        std::swap(f[0], f[2]);
    }
  }
  if (opt.load_body) {
  auto body = read_grab_body(sequence, root, std::nullopt);
  out.body_params = body;
  out.body_params.poses.resize(T, 165);
  out.body_params.translation.resize(T, 3);
  for (size_t t = 0; t < T; ++t) {
    if (frames[t] >= body.poses.rows())
      throw std::invalid_argument("GRAB body frame mismatch");
    out.body_params.poses.row(t) = body.poses.row(frames[t]);
    out.body_params.translation.row(t) = body.translation.row(frames[t]);
  }
  if (body.expression) {
    auto e = umr::array_tensor(*body.expression);
    auto idx = at::from_blob(const_cast<int64_t *>(frames.data()), {int64_t(T)},
                             at::kLong);
    out.body_params.expression = umr::tensor_array(e.index_select(0, idx));
  }
  out.body_params.fps = opt.fps;
  auto ends = umr::Value::array();
  ends.items = {umr::Value::integer(std::to_string(frames.front())),
                umr::Value::integer(std::to_string(frames.back() + 1))};
  out.body_params.meta.set("source_frames", ends);
  out.body_params.meta.set(
      "stride", umr::Value::integer(std::to_string(T > 1 ? stride : 1)));
  auto models = model_root;
  if (models.empty())
    if (auto *e = std::getenv("EMR_BODY_MODELS_DIR"))
      models = e;
  if (models.empty())
    throw std::invalid_argument("GRAB body model root missing");
  out.body = smplx_motion(out.body_params, models);
  }
  auto set = [&](const char *k, const std::string &v) {
    out.meta.set(k, umr::Value::string(v));
  };
  set("dataset", "grab");
  set("sequence", rel.generic_string());
  set("object_mesh", objpath);
  set("subject", text(data, "sbj_id", rel.parent_path().filename().string()));
  set("object",
      text(data, "obj_name", std::filesystem::path(objpath).stem().string()));
  set("intent", text(data, "motion_intent", ""));
  if (!opt.load_body) set("gender", text(data, "gender", ""));
  set("crop", opt.window ? "window" : "contact_both");
  out.meta.set("fps", umr::Value::floating(opt.fps));
  out.meta.set("source_fps", umr::Value::floating(src));
  if (!opt.load_body) {
    out.meta.set("source_num_frames", umr::Value::integer(std::to_string(n)));
    out.meta.set("stride", umr::Value::integer(std::to_string(stride)));
  }
  auto sf = umr::Value::array();
  for (auto f : frames)
    sf.items.push_back(umr::Value::integer(std::to_string(f)));
  out.meta.set("source_frames", std::move(sf));
  return out;
}
} // namespace htmr::emr::hoi
