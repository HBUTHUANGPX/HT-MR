// MANO operation order follows smplx.MANO and smplx.lbs on CPU.
// Default ManoAdapter is float32; explicit injected float64 models are supported.
#include "mano.hpp"
#include "umr/pickle.hpp"
#include "umr/smplx.hpp"
#include "umr/body_reductions.hpp"
#include "umr/value.hpp"
#include <ATen/TensorIndexing.h>
#include <cstring>
#include <map>
namespace htmr::emr::hoi {
namespace {
using namespace umr;
using at::indexing::Slice;
Pickle model_state(const Pickle &p) {
  for (auto i = p->items.rbegin(); i != p->items.rend(); ++i)
    if ((*i)->kind == PickleValue::Kind::Dict)
      return *i;
  throw Error("ValueError", "Model pickle instance has no state: " + p->text);
}
Array model_array(const Pickle &p) {
  if (p->array)
    return *p->array;
  auto state = model_state(p);
  if (p->text == "chumpy.ch.Ch") {
    auto x = state->find("x");
    if (x && x->array)
      return *x->array;
    throw Error("ValueError", "Unsupported Chumpy model expression");
  }
  bool csr = p->text.find("csr_matrix") != std::string::npos;
  bool csc = p->text.find("csc_matrix") != std::string::npos;
  if (csr || csc) {
    auto shape = state->find("_shape");
    if (!shape || shape->items.size() != 2 ||
        shape->items[0]->kind != PickleValue::Kind::Integer ||
        shape->items[1]->kind != PickleValue::Kind::Integer ||
        shape->items[0]->integer < 0 || shape->items[1]->integer < 0)
      throw Error("ValueError", "Invalid sparse model shape");
    int64_t rows = shape->items[0]->integer, cols = shape->items[1]->integer;
    auto field = [&](const char *key) {
      auto v = state->find(key);
      if (!v || !v->array || v->array->shape.size() != 1)
        throw Error("ValueError",
                    std::string("Invalid sparse model array: ") + key);
      return array_tensor(*v->array).contiguous();
    };
    auto values = field("data"), indices = field("indices").to(at::kLong),
         pointers = field("indptr").to(at::kLong);
    int64_t major = csr ? rows : cols, minor = csr ? cols : rows;
    if (major == INT64_MAX || pointers.numel() != major + 1 ||
        indices.numel() != values.numel() ||
        pointers.data_ptr<int64_t>()[0] != 0)
      throw Error("ValueError", "Invalid sparse model pointer shape");
    auto *ptr = pointers.data_ptr<int64_t>();
    for (int64_t i = 0; i < major; ++i)
      if (ptr[i] < 0 || ptr[i + 1] < ptr[i] || ptr[i + 1] > values.numel())
        throw Error("ValueError", "Invalid sparse model pointer range");
    for (int64_t j = 0; j < ptr[major]; ++j)
      if (indices.data_ptr<int64_t>()[j] < 0 ||
          indices.data_ptr<int64_t>()[j] >= minor)
        throw Error("ValueError", "Invalid sparse model index range");
    auto dense = at::zeros({rows, cols}, values.options());
    auto add = [&]<class T>() {
      auto *dst = dense.data_ptr<T>();
      auto *src = values.data_ptr<T>();
      for (int64_t i = 0; i < (csr ? rows : cols); ++i)
        for (auto j = pointers.data_ptr<int64_t>()[i];
             j < pointers.data_ptr<int64_t>()[i + 1]; ++j) {
          auto index = indices.data_ptr<int64_t>()[j];
          dst[csr ? i * cols + index : index * cols + i] += src[j];
        }
    };
    if (values.scalar_type() == at::kDouble)
      add.operator()<double>();
    else if (values.scalar_type() == at::kFloat)
      add.operator()<float>();
    else
      throw Error("ValueError", "Unsupported model sparse scalar type");
    if (csc) {
      // scipy CSC.toarray defaults to Fortran order. Preserve strides because
      // the ATen einsum reduction dispatch depends on the regressor layout.
      auto packed = tensor_array(dense.t().contiguous());
      return make_array(
          packed.dtype, {size_t(rows), size_t(cols)}, true,
          std::vector<std::byte>(packed.data, packed.data + packed.nbytes));
    }
    return tensor_array(dense);
  }
  throw Error("ValueError", "Unsupported model pickle array: " + p->text);
}
at::Tensor rodrigues(const at::Tensor &vectors) {
  auto angle = at::norm(vectors + 1e-8, 2, {1}, true);
  auto direction = vectors / angle;
  auto cosine = at::cos(angle).unsqueeze(1), sine = at::sin(angle).unsqueeze(1);
  auto split = direction.split(1, 1);
  auto rx = split[0], ry = split[1], rz = split[2];
  auto zeros = at::zeros({vectors.size(0), 1}, vectors.options());
  auto k = at::cat({zeros, -rz, ry, rz, zeros, -rx, -ry, rx, zeros}, 1)
               .view({vectors.size(0), 3, 3});
  auto identity = at::eye(3, vectors.options()).unsqueeze(0);
  // Build the autograd branches in Python's left-to-right order. C++ is free
  // to evaluate the right operand first, changing accumulation into K when
  // differentiating the two Rodrigues terms in float32.
  auto linear = identity + sine * k;
  auto one_minus_cosine = 1 - cosine;
  auto square = at::bmm(k, k);
  auto quadratic = one_minus_cosine * square;
  return linear + quadratic;
}

at::Tensor tensor(const ManoMatrix &m) {
  return at::from_blob(const_cast<double *>(m.data()), {m.rows(), m.cols()},
                       at::kDouble)
      .clone();
}
void shape(const at::Tensor &t, std::initializer_list<int64_t> dims,
           const char *name) {
  if (t.sizes() != at::IntArrayRef(dims))
    throw std::invalid_argument(std::string("MANO shape: ") + name);
  if (t.is_floating_point() && !at::isfinite(t).all().item<bool>())
    throw std::invalid_argument(std::string("MANO nonfinite: ") + name);
}
std::filesystem::path resolve(std::filesystem::path p, bool right) {
  if (!std::filesystem::is_directory(p))
    return p;
  for (auto sub : {"", "mano"})
    for (auto ext : {".pkl", ".npz"}) {
      auto file =
          p / sub / (std::string("MANO_") + (right ? "RIGHT" : "LEFT") + ext);
      if (std::filesystem::is_regular_file(file))
        return file;
    }
  throw std::invalid_argument("MANO model not found: " + p.string());
}
ManoMatrix matrix(at::Tensor t) {
  t = t.contiguous();
  return Eigen::Map<ManoMatrix>(t.data_ptr<double>(), t.size(0), t.size(1));
}
} // namespace
struct NativeManoModel::Impl {
  ManoOptions options;
  at::Tensor base, shapes, posedirs, regressor, weights, mean, components,
      parents;
  std::vector<int> parent_ids, parts;
  std::vector<Eigen::Vector3i> faces;
  int betas = 10;
  std::pair<at::Tensor, at::Tensor> lbs(const at::Tensor &beta,
                                        const at::Tensor &full,
                                        const at::Tensor &trans) const {
    using at::indexing::Slice;
    auto batch = full.size(0);
    auto opts = full.options();
    auto shaped = base + at::einsum("bl,mkl->bmk", {beta, shapes});
    // smplx.MANO uses the ambient Torch einsum context. The single-thread
    // SMPL-X vertex reduction profile changes float32 MANO batches (e.g. the
    // nine-frame ARCTIC sequence), including their contact surface normals.
    auto joints = at::einsum("bik,ji->bjk", {shaped, regressor});
    auto rotations = rodrigues(full.reshape({-1, 3})).view({batch, 16, 3, 3});
    auto feature = (rotations.slice(1, 1) - at::eye(3, opts)).view({batch, -1});
    auto offsets = options.pose_blend_profile == ManoPoseBlendProfile::RecordedLocal
                       ? umr::body_pose_blend_local(feature, posedirs)
                       : at::matmul(feature, posedirs);
    auto posed = offsets.view({batch, -1, 3}) + shaped;
    auto jc = joints.unsqueeze(-1);
    auto relative = jc.clone();
    relative.index({Slice(), Slice(1)}) -=
        jc.index({Slice(), parents.slice(0, 1)});
    auto local = at::cat({at::constant_pad_nd(rotations.reshape({-1, 3, 3}),
                                              {0, 0, 0, 1}, 0),
                          at::constant_pad_nd(relative.reshape({-1, 3, 1}),
                                              {0, 0, 0, 1}, 1)},
                         2)
                     .reshape({batch, 16, 4, 4});
    std::vector<at::Tensor> chain{local.select(1, 0)};
    for (int j = 1; j < 16; ++j)
      chain.push_back(at::matmul(chain.at(parent_ids[j]), local.select(1, j)));
    auto world = at::stack(chain, 1);
    auto posed_joints = world.index({Slice(), Slice(), Slice(0, 3), 3});
    auto rel =
        world - at::constant_pad_nd(
                    at::matmul(world, at::constant_pad_nd(jc, {0, 0, 0, 1}, 0)),
                    {3, 0, 0, 0, 0, 0, 0, 0}, 0);
    auto w = weights.unsqueeze(0).expand({batch, -1, -1});
    auto t = at::matmul(w, rel.view({batch, 16, 16})).view({batch, -1, 4, 4});
    auto homo = at::cat({posed, at::ones({batch, posed.size(1), 1}, opts)}, 2);
    auto v = at::matmul(t, homo.unsqueeze(-1))
                 .index({Slice(), Slice(), Slice(0, 3), 0});
    return {(v + trans.unsqueeze(1)).contiguous(),
            (posed_joints + trans.unsqueeze(1)).contiguous()};
  }
  at::Tensor beta(const ManoMatrix &b, int64_t frames) const {
    if (b.size() == 0)
      return at::zeros({frames, betas}, base.options());
    if (b.cols() != betas || (b.rows() != 1 && b.rows() != frames) ||
        !b.allFinite())
      throw std::invalid_argument("MANO beta shape or finite values");
    return tensor(b)
        .to(base.scalar_type())
        .expand({frames, betas})
        .contiguous();
  }
  NativeManoSequence
  output(const std::pair<at::Tensor, at::Tensor> &raw) const {
    auto v = raw.first.to(at::kDouble), j = raw.second.to(at::kDouble);
    NativeManoSequence out;
    out.right = options.right;
    out.faces = faces;
    out.skinning_part = parts;
    out.vertices.resize(v.size(0));
    out.keypoints.resize(v.size(0));
    constexpr int order[] = {0, 13, 14, 15, 16, 1,  2, 3, 17, 4, 5,
                             6, 18, 10, 11, 12, 19, 7, 8, 9,  20};
    for (int64_t f = 0; f < v.size(0); ++f) {
      auto &verts = out.vertices[f];
      verts.resize(v.size(1));
      for (int64_t i = 0; i < v.size(1); ++i)
        verts[i] = Eigen::Map<const Vec3>(v.data_ptr<double>() +
                                          (f * v.size(1) + i) * 3);
      for (int q = 0; q < 21; ++q)
        out.keypoints[f][q] =
            order[q] < 16 ? Vec3(Eigen::Map<const Vec3>(
                                j.data_ptr<double>() + (f * 16 + order[q]) * 3))
                          : verts[options.tip_vertices[order[q] - 16]];
    }
    return out;
  }
};
NativeManoModel::NativeManoModel(const std::filesystem::path &input,
                                 const ManoOptions &o)
    : impl_(std::make_unique<Impl>()) {
  auto &i = *impl_;
  i.options = o;
  if (o.num_betas < 1 || o.num_pca_components < 1 || o.num_pca_components > 45)
    throw std::invalid_argument("MANO invalid component count");
  if (o.num_pca_components == 45)
    i.options.use_pca = false;
  auto path = resolve(input, o.right);
  std::map<std::string, at::Tensor> fields;
  const std::set<std::string> keys{
      "v_template",    "shapedirs", "posedirs",   "J_regressor",     "weights",
      "kintree_table", "f",         "hands_mean", "hands_components"};
  if (path.extension() == ".pkl") {
    auto root = umr::read_pickle(path);
    for (auto &key : keys) {
      auto p = root->find(key);
      if (!p)
        throw std::invalid_argument("MANO missing " + key);
      fields[key] = umr::array_tensor(model_array(p));
    }
  } else if (path.extension() == ".npz") {
    for (auto &[key, a] : umr::load_cache_fields(path, keys))
      fields[key] = umr::array_tensor(a);
  } else
    throw std::invalid_argument("MANO expected .pkl or .npz");
  auto get = [&](const char *k) {
    auto f = fields.find(k);
    if (f == fields.end())
      throw std::invalid_argument(std::string("MANO missing ") + k);
    return f->second;
  };
  auto f64 = [&](const char *k) {
    return get(k).to(at::kFloat).to(at::kDouble);
  };
  i.base =
      o.template_vertices ? tensor(*o.template_vertices) : f64("v_template");
  if (i.base.dim() != 2 || i.base.size(1) != 3 ||
      !at::isfinite(i.base).all().item<bool>())
    throw std::invalid_argument("MANO template shape/finite");
  auto V = i.base.size(0);
  auto shapes = get("shapedirs");
  if (shapes.dim() != 3 || shapes.size(0) != V || shapes.size(1) != 3)
    throw std::invalid_argument("MANO shapedirs shape");
  i.betas = std::min(o.num_betas, shapes.size(2) < 300 ? 10 : 300);
  if (shapes.size(2) < i.betas)
    throw std::invalid_argument("MANO insufficient shape components");
  i.shapes = shapes.slice(2, 0, i.betas).to(at::kFloat).to(at::kDouble);
  auto pd = get("posedirs");
  shape(pd, {V, 3, 135}, "posedirs");
  i.posedirs = pd.reshape({V * 3, 135}).t().to(at::kFloat).to(at::kDouble);
  i.regressor = f64("J_regressor");
  shape(i.regressor, {16, V}, "J_regressor");
  i.weights = f64("weights");
  shape(i.weights, {V, 16}, "weights");
  auto kt = get("kintree_table");
  shape(kt, {2, 16}, "kintree_table");
  i.parents = kt.select(0, 0).to(at::kFloat).to(at::kLong).contiguous();
  i.parents[0] = -1;
  for (int j = 0; j < 16; ++j) {
    int p = i.parents.data_ptr<int64_t>()[j];
    if (j && (p < 0 || p >= j))
      throw std::invalid_argument("MANO invalid parent tree");
    i.parent_ids.push_back(p);
  }
  auto mean = get("hands_mean").to(at::kDouble);
  shape(mean, {45}, "hands_mean");
  i.mean = o.flat_hand_mean ? at::zeros_like(mean) : mean;
  auto comp = get("hands_components").to(at::kDouble);
  shape(comp, {45, 45}, "hands_components");
  i.components = comp.slice(0, 0, o.num_pca_components);
  auto fs = get("f").to(at::kLong).contiguous();
  if (fs.dim() != 2 || fs.size(1) != 3)
    throw std::invalid_argument("MANO faces shape");
  for (int64_t f = 0; f < fs.size(0); ++f) {
    Eigen::Vector3i face;
    for (int d = 0; d < 3; ++d) {
      auto idx = fs.data_ptr<int64_t>()[f * 3 + d];
      if (idx < 0 || idx >= V)
        throw std::invalid_argument("MANO face index");
      face[d] = idx;
    }
    i.faces.push_back(face);
  }
  for (int v : o.tip_vertices)
    if (v < 0 || v >= V)
      throw std::invalid_argument("MANO tip vertex out of bounds");
  if (o.precision == ManoPrecision::Float32) {
    i.base = i.base.to(at::kFloat);
    i.shapes = i.shapes.to(at::kFloat);
    i.regressor = i.regressor.to(at::kFloat);
    i.posedirs = i.posedirs.to(at::kFloat);
    i.weights = i.weights.to(at::kFloat);
    i.mean = i.mean.to(at::kFloat);
    i.components = i.components.to(at::kFloat);
  }
  auto parts = i.weights.argmax(1).contiguous();
  for (int64_t v = 0; v < V; ++v)
    i.parts.push_back(parts.data_ptr<int64_t>()[v]);
}
NativeManoModel::~NativeManoModel() = default;
NativeManoModel::NativeManoModel(NativeManoModel &&) noexcept = default;
NativeManoModel &
NativeManoModel::operator=(NativeManoModel &&) noexcept = default;
int NativeManoModel::num_betas() const { return impl_->betas; }
ManoPrecision NativeManoModel::precision() const {
  return impl_->options.precision;
}
at::Tensor NativeManoModel::vertices(const at::Tensor &global_orient,
                                     const at::Tensor &hand_pose,
                                     const at::Tensor &translation,
                                     const at::Tensor &betas) const {
  const auto &i = *impl_;
  auto input = [&](const at::Tensor &value, const char *name) {
    if (!value.defined() || !value.is_cpu() || !value.is_floating_point())
      throw std::invalid_argument(std::string("MANO tensor device/type: ") +
                                  name);
    return value.to(i.base.scalar_type());
  };
  auto go = input(global_orient, "global_orient");
  if (go.dim() != 2 || go.size(0) <= 0)
    throw std::invalid_argument("MANO tensor pose frame count");
  auto frames = go.size(0);
  shape(go, {frames, 3}, "global_orient");
  auto hand = input(hand_pose, "hand_pose");
  shape(hand, {frames, i.options.use_pca ? i.options.num_pca_components : 45},
        "hand_pose");
  auto tr = at::zeros({frames, 3}, i.base.options());
  if (translation.defined() && translation.numel()) {
    tr = input(translation, "translation");
    shape(tr, {frames, 3}, "translation");
  }
  auto beta = at::zeros({frames, i.betas}, i.base.options());
  if (betas.defined() && betas.numel()) {
    beta = input(betas, "betas");
    if (beta.dim() != 2 || beta.size(1) != i.betas ||
        (beta.size(0) != 1 && beta.size(0) != frames))
      throw std::invalid_argument("MANO tensor beta shape");
    shape(beta, {beta.size(0), i.betas}, "betas");
    beta = beta.expand({frames, i.betas}).contiguous();
  }
  if (i.options.use_pca)
    hand = at::einsum("bi,ij->bj", {hand, i.components});
  auto full = at::cat({go, hand}, 1);
  full += at::cat({at::zeros({3}, i.base.options()), i.mean}, 0);
  return i.lbs(beta, full, tr).first;
}
NativeManoSequence NativeManoModel::forward(const ManoParameters &p) const {
  auto &i = *impl_;
  auto frames = p.global_orient.rows();
  int width = i.options.use_pca ? i.options.num_pca_components : 45;
  if (frames <= 0 || p.global_orient.cols() != 3 ||
      p.hand_pose.rows() != frames || p.hand_pose.cols() != width ||
      !p.global_orient.allFinite() || !p.hand_pose.allFinite())
    throw std::invalid_argument("MANO pose shape or finite values");
  auto beta = i.beta(p.betas, frames);
  auto tr = at::zeros({frames, 3}, i.base.options());
  if (p.translation.size()) {
    if (p.translation.rows() != frames || p.translation.cols() != 3 ||
        !p.translation.allFinite())
      throw std::invalid_argument("MANO translation shape or finite values");
    tr = tensor(p.translation).to(i.base.scalar_type());
  }
  auto hand = tensor(p.hand_pose).to(i.base.scalar_type());
  if (i.options.use_pca)
    hand = at::einsum("bi,ij->bj", {hand, i.components});
  auto full =
      at::cat({tensor(p.global_orient).to(i.base.scalar_type()), hand}, 1);
  full += at::cat({at::zeros({3}, i.base.options()), i.mean}, 0);
  return i.output(i.lbs(beta, full, tr));
}
NativeManoRest NativeManoModel::flat_rest(const ManoMatrix &b) const {
  auto &i = *impl_;
  auto full =
      at::cat({at::zeros({1, 3}, i.base.options()), -i.mean.unsqueeze(0)}, 1);
  full += at::cat({at::zeros({3}, i.base.options()), i.mean}, 0);
  auto out =
      i.output(i.lbs(i.beta(b, 1), full, at::zeros({1, 3}, i.base.options())));
  return {std::move(out.vertices[0]), out.keypoints[0], std::move(out.faces),
          std::move(out.skinning_part)};
}
ManoMatrix NativeManoModel::shaped_template(const ManoMatrix &b) const {
  auto &i = *impl_;
  return matrix(
      (i.base + at::einsum("vck,k->vc", {i.shapes, i.beta(b, 1).select(0, 0)}))
          .to(at::kDouble));
}
ManoMatrix NativeManoModel::template_vertices() const {
  return matrix(impl_->base.to(at::kDouble));
}
Vec3 mano_mirror_translation_offset(const std::filesystem::path &right_path,
                                    const std::filesystem::path &left_path,
                                    const std::optional<ManoMatrix> &subject) {
  ManoOptions left_options;
  left_options.right = false;
  left_options.flat_hand_mean = true;
  left_options.template_vertices = subject;
  NativeManoModel left(left_path, left_options);
  auto left_template = left.template_vertices();
  // Python constructs both offset models in float32 (including a supplied
  // ndarray template).
  for (int64_t i = 0; i < left_template.size(); ++i)
    left_template.data()[i] = double(float(left_template.data()[i]));
  ManoMatrix mirrored = left_template;
  mirrored.col(0) = -mirrored.col(0);
  ManoOptions right_options;
  right_options.flat_hand_mean = true;
  right_options.template_vertices = mirrored;
  NativeManoModel right(right_path, right_options);
  auto run = [](NativeManoModel &model) {
    auto &i = *model.impl_;
    i.base = i.base.to(at::kFloat);
    i.shapes = i.shapes.to(at::kFloat);
    i.regressor = i.regressor.to(at::kFloat);
    i.posedirs = i.posedirs.to(at::kFloat);
    i.weights = i.weights.to(at::kFloat);
    return i
        .lbs(at::zeros({1, i.betas}, at::kFloat),
             at::zeros({1, 48}, at::kFloat), at::zeros({1, 3}, at::kFloat))
        .first;
  };
  auto vl = run(left), vr = run(right);
  if (vl.sizes() != vr.sizes())
    throw std::invalid_argument("MANO left/right topology mismatch");
  Vec3 sum = Vec3::Zero();
  for (int64_t v = 0; v < vl.size(1); ++v)
    for (int d = 0; d < 3; ++d) {
      double reflected = 0;
      for (int k = 0; k < 3; ++k)
        reflected = std::fma(double(vl.data_ptr<float>()[v * 3 + k]),
                             k == d ? (d == 0 ? -1. : 1.) : 0., reflected);
      sum[d] += reflected - double(vr.data_ptr<float>()[v * 3 + d]);
    }
  return sum / double(vl.size(1));
}

} // namespace htmr::emr::hoi
