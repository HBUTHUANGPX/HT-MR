#include "emr/human/scipy_math.hpp"
#include "dataset_inputs.hpp"
#include "dataset_inputs_pickle.hpp"
#include "umr/aten_runtime.hpp"
#include "umr/smplx.hpp"
#include <algorithm>
#include <fstream>
#include <limits>
#include <map>
namespace htmr::emr::hoi {
namespace {
using P = umr::Pickle;
using K = umr::PickleValue::Kind;
P need(const P &p, const std::string &key) {
  auto v = p ? p->find(key) : P{};
  if (!v)
    throw std::invalid_argument("OakInk2 missing " + key);
  return v;
}
at::Tensor array(const P &p) {
  if (!p || !p->array)
    throw std::invalid_argument("OakInk2 expected array");
  return umr::array_tensor(*p->array);
}
std::vector<int64_t> integers(const P &p) {
  std::vector<int64_t> out;
  if (p->array) {
    auto t = array(p).to(at::kLong).contiguous();
    out.assign(t.data_ptr<int64_t>(), t.data_ptr<int64_t>() + t.numel());
  } else
    for (auto &v : p->items) {
      if (v->kind != K::Integer)
        throw std::invalid_argument("OakInk2 frame ID must be integer");
      out.push_back(v->integer);
    }
  return out;
}
P frame(const P &dict, int64_t id) {
  for (auto &[key, v] : dict->entries) {
    if (key->kind == K::Integer && key->integer == id)
      return v;
    if (key->array && key->array->shape.empty() &&
        array(key).item<int64_t>() == id)
      return v;
  }
  return {};
}
std::filesystem::path mano_path(const std::filesystem::path &p, bool left) {
  auto folder = std::filesystem::is_directory(p) ? p : p.parent_path();
  if (!left && std::filesystem::is_regular_file(p))
    return p;
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto q =
          folder / sub / (std::string(left ? "MANO_LEFT" : "MANO_RIGHT") + ext);
      if (std::filesystem::is_regular_file(q))
        return q;
    }
  throw std::invalid_argument("OakInk2 MANO model absent");
}
ManoMatrix matrix(at::Tensor t) {
  t = t.to(at::kDouble).contiguous();
  if (t.dim() != 2)
    throw std::invalid_argument("OakInk2 matrix rank");
  return Eigen::Map<ManoMatrix>(t.data_ptr<double>(), t.size(0), t.size(1));
}
at::Tensor root_regressor(const std::filesystem::path &path) {
  if (path.extension() == ".npz") {
    for (auto &[key, a] : umr::load_cache_fields(path, {"J_regressor"}))
      if (key == "J_regressor")
        return umr::array_tensor(a).to(at::kFloat).select(0, 0);
    throw std::invalid_argument("MANO regressor absent");
  }
  auto p = need(umr::read_pickle(path), "J_regressor");
  if (p->array)
    return array(p).to(at::kFloat).select(0, 0);
  P state;
  for (auto i = p->items.rbegin(); i != p->items.rend(); ++i)
    if ((*i)->kind == K::Dict) {
      state = *i;
      break;
    }
  bool csr = p->text.find("csr_matrix") != std::string::npos,
       csc = p->text.find("csc_matrix") != std::string::npos;
  if (!state || (!csr && !csc))
    throw std::invalid_argument("OakInk2 unsupported sparse MANO regressor");
  auto dims = integers(need(state, "_shape"));
  if (dims.size() != 2 || dims[0] < 1 || dims[1] < 1)
    throw std::invalid_argument("OakInk2 sparse regressor shape");
  auto values = array(need(state, "data")),
       indices = array(need(state, "indices")).to(at::kLong).contiguous(),
       ptr = array(need(state, "indptr")).to(at::kLong).contiguous();
  auto row = at::zeros({dims[1]}, values.options());
  int64_t major = csr ? dims[0] : dims[1], minor = csr ? dims[1] : dims[0];
  if (ptr.numel() != major + 1 || values.numel() != indices.numel() ||
      ptr[0].item<int64_t>() != 0)
    throw std::invalid_argument("OakInk2 sparse regressor pointer shape");
  auto ix = indices.data_ptr<int64_t>(), ip = ptr.data_ptr<int64_t>();
  for (int64_t i = 0; i < major; ++i) {
    if (ip[i] < 0 || ip[i + 1] < ip[i] || ip[i + 1] > values.numel())
      throw std::invalid_argument("OakInk2 sparse regressor pointer range");
    for (auto j = ip[i]; j < ip[i + 1]; ++j) {
      if (ix[j] < 0 || ix[j] >= minor)
        throw std::invalid_argument("OakInk2 sparse regressor index");
      if (csr ? i == 0 : ix[j] == 0) {
        int64_t col = csr ? ix[j] : i;
        row[col] += values[j];
      }
    }
  }
  return row.to(at::kFloat);
}
void mirror(Points &points) {
  for (auto &p : points) {
    Vec3 v;
    for (int i = 0; i < 3; ++i) {
      double s = 0;
      for (int k = 0; k < 3; ++k)
        s = std::fma(p[k], i == k ? (i == 0 ? -1. : 1.) : 0., s);
      v[i] = s;
    }
    p = v;
  }
}
Vec3 rotvec(const double *wxyz) {
  double w = wxyz[0], x = wxyz[1], y = wxyz[2], z = wxyz[3];
  double n = htmr::emr::detail::scipy_norm4(x, y, z, w);
  if (!(n > 0) || !std::isfinite(n))
    throw std::invalid_argument("OakInk2 invalid quaternion");
  x /= n;
  y /= n;
  z /= n;
  w /= n;
  if (w < 0 ||
      (w == 0 && (x < 0 || (x == 0 && (y < 0 || (y == 0 && z < 0)))))) {
    w = -w;
    x = -x;
    y = -y;
    z = -z;
  }
  double angle = 2. * std::atan2(htmr::emr::detail::scipy_norm3(x, y, z), w),
         a2 = angle * angle;
  double (*volatile sine)(double) = std::sin;
  double scale = angle <= 1e-3 ? 2. + a2 / 12. + 7. * a2 * a2 / 2880.
                               : angle / sine(angle / 2.);
  return Vec3(scale * x, scale * y, scale * z);
}
std::filesystem::path mesh_path(const std::filesystem::path &root,
                                const std::string &obj, bool required) {
  for (auto base : {"object_repair", "object_raw"}) {
    auto p = root / base / "align_ds" / obj / "model.obj";
    if (std::filesystem::is_regular_file(p))
      return p;
  }
  if (required)
    throw std::invalid_argument("OakInk2 object mesh absent: " + obj);
  return {};
}
umr::Value ids_value(const std::vector<int64_t> &ids) {
  auto v = umr::Value::array();
  for (auto i : ids)
    v.items.push_back(umr::Value::integer(std::to_string(i)));
  return v;
}
} // namespace
NativeHoiInput load_oakink2_hoi_input(const std::filesystem::path &root,
                                      const OakInk2Primitive &clip,
                                      const NativeHoiInputOptions &options) {
  umr::initialize_aten_runtime();
  if (!std::isfinite(options.fps) || options.fps <= 0 ||
      !std::isfinite(options.contact_pad_s) || options.contact_pad_s < 0 ||
      options.max_frames == 0)
    throw std::invalid_argument("OakInk2 frame options");
  double ratio = 120. / options.fps, stride = std::nearbyint(ratio),
         padding = std::nearbyint(options.contact_pad_s * 120.);
  if (!std::isfinite(ratio) || stride < 1 || stride >= double(INT64_MAX) ||
      std::abs(ratio - stride) > 1e-9 || !std::isfinite(padding) ||
      padding >= double(INT64_MAX))
    throw std::invalid_argument("OakInk2 fps must divide 120/padding overflow");
  auto anno =
      read_dataset_pickle(root / "anno_preview" / (clip.sequence + ".pkl"));
  auto mocap = integers(need(anno, "mocap_frame_id_list"));
  if (mocap.empty() || mocap.back() == INT64_MAX || clip.start > clip.stop ||
      clip.start < INT64_MIN + int64_t(padding) ||
      clip.stop > INT64_MAX - int64_t(padding))
    throw std::invalid_argument("OakInk2 empty/invalid source window");
  int64_t lo = std::max(mocap.front(), clip.start - int64_t(padding)),
          hi = std::min(mocap.back() + 1, clip.stop + int64_t(padding));
  if (options.window) {
    lo = std::max(lo, options.window->first);
    hi = std::min(hi, options.window->second);
  }
  if (lo >= hi)
    throw std::invalid_argument("OakInk2 empty selected window");
  NativeHoiInput out;
  out.dataset = "oakink2";
  out.sequence = clip.id;
  out.fps = options.fps;
  out.source_fps = 120.;
  out.raw_annotation = anno;
  for (int64_t id = lo; id < hi;) {
    out.source_frames.push_back(id);
    out.source_times.push_back(double(id) / 120.);
    if (options.max_frames && out.source_frames.size() == *options.max_frames)
      break;
    if (int64_t(stride) >= hi - id)
      break;
    id += int64_t(stride);
  }
  auto raw = need(anno, "raw_mano"), objects = need(anno, "obj_transf");
  auto transforms = need(objects, clip.object);
  for (auto id : out.source_frames)
    if (!frame(raw, id) || !frame(transforms, id))
      throw std::invalid_argument(
          "OakInk2 selected frame lacks hand/object annotation: " +
          std::to_string(id));
  if (options.hand_side && (*options.hand_side < 0 || *options.hand_side > 1))
    throw std::invalid_argument("OakInk2 invalid hand selection");
  auto right = mano_path(options.mano_models, false);
  auto left = !options.hand_side || *options.hand_side == 1 ?
      mano_path(options.mano_models, true) : std::filesystem::path{};
  auto n = out.source_frames.size();
  auto spreads = umr::Value::object();
  for (int side = 0; side < 2; ++side) {
    if (options.hand_side && *options.hand_side != side) continue;
    auto &h = out.hands[side];
    std::string prefix = side ? "lh__" : "rh__";
    h.raw = raw;
    h.model = right;
    h.template_name = side ? "oakink2_betas (mirrored)" : "oakink2_betas";
    h.reposing_mirrored = side;
    ManoMatrix betas(n, 10), translation(n, 3);
    h.reposing.global_orient.resize(n, 3);
    h.reposing.hand_pose.resize(n, 45);
    for (size_t t = 0; t < n; ++t) {
      auto f = frame(raw, out.source_frames[t]);
      auto q = matrix(array(need(f, prefix + "pose_coeffs")).reshape({16, 4}));
      auto tsl = matrix(array(need(f, prefix + "tsl")).reshape({1, 3}));
      betas.row(t) =
          matrix(array(need(f, prefix + "betas")).reshape({1, 10})).row(0);
      translation.row(t) = tsl.row(0);
      for (int j = 0; j < 16; ++j) {
        auto aa = rotvec(q.row(j).data());
        if (j == 0)
          h.reposing.global_orient.row(t) = aa.transpose();
        else
          h.reposing.hand_pose.block<1, 3>(t, (j - 1) * 3) = aa.transpose();
      }
    }
    if (!betas.allFinite() || !translation.allFinite())
      throw std::invalid_argument("OakInk2 nonfinite MANO annotations");
    double spread = (betas.rowwise() - betas.row(0)).cwiseAbs().maxCoeff();
    spreads.set(side ? "left" : "right", umr::Value::floating(spread));
    ManoOptions shape_options;
    shape_options.right = !side;
    shape_options.flat_hand_mean = true;
    NativeManoModel source(side ? left : right, shape_options);
    ManoMatrix beta = betas.topRows(1);
    auto original = source.shaped_template(beta);
    h.template_vertices = original;
    auto v = at::from_blob(original.data(), {original.rows(), 3}, at::kDouble)
                 .to(at::kFloat);
    auto regressor = root_regressor(side ? left : right);
    if (regressor.numel() != v.size(0))
      throw std::invalid_argument("OakInk2 regressor/template dimension");
    auto root_joint = regressor.matmul(v).to(at::kDouble).contiguous();
    Vec3 root_point = Eigen::Map<Vec3>(root_joint.data_ptr<double>());
    h.reposing.translation = translation.rowwise() - root_point.transpose();
    if (side) {
      h.template_vertices.col(0) = -h.template_vertices.col(0);
      h.reposing.global_orient.col(1) = -h.reposing.global_orient.col(1);
      h.reposing.global_orient.col(2) = -h.reposing.global_orient.col(2);
      for (int k = 0; k < 45; ++k)
        if (k % 3)
          h.reposing.hand_pose.col(k) = -h.reposing.hand_pose.col(k);
      auto offset = mano_mirror_translation_offset(right, left, original);
      for (size_t t = 0; t < n; ++t) {
        Points p{h.reposing.translation.row(t).transpose()};
        mirror(p);
        h.reposing.translation.row(t) = (p[0] + offset).transpose();
      }
    }
    ManoOptions adapter_options;
    adapter_options.flat_hand_mean = true;
    adapter_options.template_vertices = h.template_vertices;
    NativeManoModel adapter(right, adapter_options);
    h.world = adapter.forward(h.reposing);
    h.rest = adapter.flat_rest();
    if (side) {
      for (auto &p : h.world.vertices)
        mirror(p);
      for (auto &k : h.world.keypoints) {
        Points p(k.begin(), k.end());
        mirror(p);
        std::copy(p.begin(), p.end(), k.begin());
      }
      h.world.right = false;
      if (options.hand_side) {
        // Hand-only consumers must have mutually consistent unmirrored world,
        // flat rest and outward winding, just as the ARCTIC/GRAB adapters.
        for (auto &f : h.world.faces) std::swap(f[0], f[2]);
        mirror(h.rest.vertices);
        for (auto &kp : h.rest.keypoints) kp[0] = -kp[0];
        for (auto &f : h.rest.faces) std::swap(f[0], f[2]);
      }
    }
  }
  out.object.fps = out.fps;
  for (auto &[key, all] : objects->entries) {
    if (key->kind != K::String)
      throw std::invalid_argument("OakInk2 object ID must be string");
    NativeHoiRawBody b;
    b.name = key->text;
    bool selected = b.name == clip.object;
    auto file = mesh_path(root, b.name, selected);
    if (!file.empty())
      b.mesh = load_raw_mesh(file);
    std::vector<int64_t> ids;
    for (auto id : out.source_frames)
      if (auto p = frame(all, id)) {
        auto m = matrix(array(p));
        if (m.rows() != 4 || m.cols() != 4 || !m.allFinite())
          throw std::invalid_argument(
              "OakInk2 object transform dimensions/finite");
        b.poses.push_back(m);
        ids.push_back(id);
      }
    b.metadata.set("source_frames", ids_value(ids));
    b.metadata.set("mesh_available", umr::Value::logical(!file.empty()));
    if (!file.empty())
      b.metadata.set(
          "mesh",
          umr::Value::string(std::filesystem::relative(file, root).string()));
    if (selected) {
      out.selected_bodies.push_back(out.raw_bodies.size());
      out.object_mesh = b.mesh;
      out.object.object_poses = b.poses;
      out.object.parts.push_back({b.mesh.vertices, b.poses});
    }
    out.raw_bodies.push_back(std::move(b));
  }
  out.metadata = clip.metadata;
  out.metadata.set("dataset", umr::Value::string("oakink2"));
  out.metadata.set("oakink2_sequence", umr::Value::string(clip.sequence));
  out.metadata.set("sequence", umr::Value::string(clip.id));
  out.metadata.set("object", umr::Value::string(clip.object));
  out.metadata.set("source_frames", ids_value(out.source_frames));
  out.metadata.set("betas_spread", spreads);
  out.metadata.set("subject", umr::Value::string(clip.sequence.substr(
                                  0, clip.sequence.find("++"))));
  out.metadata.set("source_fps", umr::Value::floating(120.));
  out.metadata.set("fps", umr::Value::floating(out.fps));
  out.metadata.set("stride",
                   umr::Value::integer(std::to_string(int64_t(stride))));
  out.metadata.set("primitive_range", ids_value({clip.start, clip.stop}));
  out.metadata.set("pad_s", umr::Value::floating(options.contact_pad_s));
  out.metadata.set("flat_hand_mean", umr::Value::logical(true));
  out.metadata.set(
      "object_mesh",
      umr::Value::string(mesh_path(root, clip.object, true).string()));
  out.model_mappings.set("human_model", umr::Value::string("mano"));
  out.model_mappings.set("body_available", umr::Value::logical(false));
  return out;
}
} // namespace htmr::emr::hoi
