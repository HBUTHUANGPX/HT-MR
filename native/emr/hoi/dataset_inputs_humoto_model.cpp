#include "dataset_inputs_humoto_model.hpp"
#include "umr/pickle.hpp"
#include "umr/smplx.hpp"
#include "umr/value.hpp"
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <map>
#include <set>
#include <torch/csrc/autograd/autograd.h>
#include <torch/optim/lbfgs.h>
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
  return (identity + sine * k) + (1 - cosine) * at::bmm(k, k);
}

} // namespace
DatasetHumotoModel::DatasetHumotoModel(const std::filesystem::path &path,
                                       bool body)
    : body_(body) {
  std::map<std::string, at::Tensor> fields;
  const std::set<std::string> keys{"v_template",  "shapedirs", "posedirs",
                                   "J_regressor", "weights",   "kintree_table"};
  if (path.extension() == ".pkl") {
    auto root = umr::read_pickle(path);
    for (const auto &key : keys) {
      auto value = root->find(key);
      if (!value)
        throw std::invalid_argument("HUMOTO model missing " + key);
      fields[key] = umr::array_tensor(model_array(value));
    }
  } else {
    for (auto &[key, value] : umr::load_cache_fields(path, keys))
      fields[key] = umr::array_tensor(value);
  }
  auto get = [&](const std::string &key) {
    if (!fields.contains(key))
      throw std::invalid_argument("HUMOTO model missing " + key);
    return fields.at(key);
  };
  auto f64 = [&](const std::string &key) {
    return get(key).to(at::kFloat).to(at::kDouble);
  };
  base_ = f64("v_template");
  auto dirs = get("shapedirs");
  if (dirs.dim() != 3 || dirs.size(2) < beta_count())
    throw std::invalid_argument("HUMOTO shape space");
  shapes_ = dirs.slice(2, 0, beta_count()).to(at::kFloat).to(at::kDouble);
  // SMPL-X concatenates the expression directions, even for zero expression.
  if (body_) {
    int start = dirs.size(2) < 400 ? 10 : 300;
    if (dirs.size(2) < start + 10)
      throw std::invalid_argument("HUMOTO expression shape space");
    shapes_ = at::cat(
        {shapes_,
         dirs.slice(2, start, start + 10).to(at::kFloat).to(at::kDouble)},
        -1);
  }
  auto pd = get("posedirs");
  posedirs_ = pd.reshape({-1, pd.size(-1)}).t().to(at::kFloat).to(at::kDouble);
  regressor_ = f64("J_regressor");
  weights_ = f64("weights");
  parents_ = get("kintree_table")
                 .select(0, 0)
                 .to(at::kFloat)
                 .to(at::kLong)
                 .contiguous();
  if (base_.dim() != 2 || base_.size(1) != 3 ||
      regressor_.sizes() != at::IntArrayRef({joint_count(), base_.size(0)}) ||
      weights_.sizes() != at::IntArrayRef({base_.size(0), joint_count()}) ||
      parents_.numel() != joint_count() ||
      posedirs_.size(0) != (joint_count() - 1) * 9)
    throw std::invalid_argument("HUMOTO model dimensions");
  parents_[0] = -1;
  for (int j = 0; j < joint_count(); ++j) {
    int parent = parents_.data_ptr<int64_t>()[j];
    if (j && (parent < 0 || parent >= j))
      throw std::invalid_argument("HUMOTO parent ordering");
    parent_ids_.push_back(parent);
  }
  for (const auto &x : {base_, shapes_, posedirs_, regressor_, weights_})
    if (!at::isfinite(x).all().item<bool>())
      throw std::invalid_argument("HUMOTO nonfinite model");
}
std::pair<at::Tensor, at::Tensor>
DatasetHumotoModel::forward(const at::Tensor &beta, const at::Tensor &full,
                            const at::Tensor &trans) const {
  using at::indexing::Slice;
  const auto batch = full.size(0), joints_count = int64_t(joint_count());
  if (full.sizes() != at::IntArrayRef({batch, joints_count, 3}) ||
      trans.sizes() != at::IntArrayRef({batch, 3}) || beta.dim() != 2 ||
      beta.size(1) != beta_count() ||
      (beta.size(0) != 1 && beta.size(0) != batch))
    throw std::invalid_argument("HUMOTO model input dimensions");
  auto betas = beta.expand({batch, -1});
  if (body_)
    betas = at::cat({betas, at::zeros({batch, 10}, beta.options())}, -1);
  auto shaped = base_ + at::einsum("bl,mkl->bmk", {betas, shapes_});
  auto joints = at::einsum("bik,ji->bjk", {shaped, regressor_});
  auto rotations =
      rodrigues(full.reshape({-1, 3})).view({batch, joints_count, 3, 3});
  auto feature =
      (rotations.slice(1, 1) - at::eye(3, full.options())).view({batch, -1});
  auto posed = at::matmul(feature, posedirs_).view({batch, -1, 3}) + shaped;
  auto jc = joints.unsqueeze(-1), relative = jc.clone();
  relative.index({Slice(), Slice(1)}) -=
      jc.index({Slice(), parents_.slice(0, 1)});
  auto local =
      at::cat(
          {at::constant_pad_nd(rotations.reshape({-1, 3, 3}), {0, 0, 0, 1}, 0),
           at::constant_pad_nd(relative.reshape({-1, 3, 1}), {0, 0, 0, 1}, 1)},
          2)
          .reshape({batch, joints_count, 4, 4});
  std::vector<at::Tensor> chain{local.select(1, 0)};
  for (int j = 1; j < joints_count; ++j)
    chain.push_back(at::matmul(chain.at(parent_ids_[j]), local.select(1, j)));
  auto world = at::stack(chain, 1);
  auto posed_joints = world.index({Slice(), Slice(), Slice(0, 3), 3});
  auto rel =
      world - at::constant_pad_nd(
                  at::matmul(world, at::constant_pad_nd(jc, {0, 0, 0, 1}, 0)),
                  {3, 0, 0, 0, 0, 0, 0, 0}, 0);
  auto t = at::matmul(weights_.unsqueeze(0).expand({batch, -1, -1}),
                      rel.view({batch, joints_count, 16}))
               .view({batch, -1, 4, 4});
  auto homo =
      at::cat({posed, at::ones({batch, posed.size(1), 1}, full.options())}, 2);
  auto v = at::matmul(t, homo.unsqueeze(-1))
               .index({Slice(), Slice(), Slice(0, 3), 0});
  return {v + trans.unsqueeze(1), posed_joints + trans.unsqueeze(1)};
}
at::Tensor DatasetHumotoModel::shaped_template(const at::Tensor &beta) const {
  return base_ + at::einsum("vck,k->vc", {shapes_.slice(2, 0, beta_count()),
                                          beta.reshape({beta_count()})});
}
at::Tensor DatasetHumotoModel::rest_lengths(const at::Tensor &beta) const {
  auto [v, j] = forward(beta, at::zeros({1, joint_count(), 3}, beta.options()),
                        at::zeros({1, 3}, beta.options()));
  std::vector<at::Tensor> values;
  if (body_) {
    const int pairs[][2] = {{1, 4},   {2, 5},   {4, 7},   {5, 8}, {16, 18},
                            {17, 19}, {18, 20}, {19, 21}, {0, 12}};
    for (auto &p : pairs)
      values.push_back(at::linalg_vector_norm(j[0][p[0]] - j[0][p[1]]));
    auto y = v[0].select(1, 1);
    values.push_back(y.max() - y.min());
  } else {
    const int tips[] = {320, 443, 671, 554, 744};
    for (int f = 0; f < 5; ++f) {
      int a = 1 + 3 * f;
      values.push_back(at::linalg_vector_norm(j[0][0] - j[0][a]));
      values.push_back(at::linalg_vector_norm(j[0][a] - j[0][a + 1]));
      values.push_back(at::linalg_vector_norm(j[0][a + 1] - j[0][a + 2]));
      values.push_back(at::linalg_vector_norm(j[0][a + 2] - v[0][tips[f]]));
    }
  }
  return at::stack(values);
}
at::Tensor DatasetHumotoModel::fit(const at::Tensor &target, double reg) const {
  at::AutoGradMode enable_grad(true);
  if (target.dim() != 1 || target.numel() != (body_ ? 10 : 20) ||
      !at::isfinite(target).all().item<bool>() || !std::isfinite(reg) ||
      reg < 0)
    throw std::invalid_argument("HUMOTO fit target");
  auto beta =
      at::zeros({1, beta_count()}, at::TensorOptions().dtype(at::kDouble));
  beta.set_requires_grad(true);
  auto weight = at::ones_like(target);
  if (body_) {
    weight.slice(0, 4, 8).fill_(30.);
    weight[9] = 10.;
  }
  torch::optim::LBFGS optimizer(
      {beta}, torch::optim::LBFGSOptions(.5).max_iter(200).line_search_fn(
                  "strong_wolfe"));
  optimizer.step([&]() {
    optimizer.zero_grad();
    auto loss = (weight * (rest_lengths(beta) - target).pow(2)).sum() +
                reg * beta.pow(2).sum();
    torch::autograd::backward({loss});
    return loss;
  });
  return beta.detach();
}
} // namespace htmr::emr::hoi
