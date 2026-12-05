#include "grab_body.hpp"
#include "raw_mesh.hpp"
#include "umr/pickle.hpp"
#include "umr/smplx.hpp"
#include "umr/unicode.hpp"
#include <cstdlib>
#include <cstring>
namespace htmr::emr::hoi {
namespace {
const umr::Array *find(const umr::Cache &c, const std::string &key) {
  for (auto &[k, a] : c)
    if (k == key)
      return &a;
  return nullptr;
}
umr::Pickle object(const umr::Array &a) {
  if (a.dtype.size() < 2 || a.dtype[1] != 'O')
    throw std::invalid_argument("GRAB expected object dictionary");
  auto p =
      umr::decode_pickle(std::vector<std::byte>(a.data, a.data + a.nbytes));
  if (p->items.size() == 1)
    p = p->items[0];
  if (p->kind != umr::PickleValue::Kind::Dict)
    throw std::invalid_argument("GRAB invalid object dictionary");
  return p;
}
umr::Pickle required(const umr::Pickle &p, const char *k) {
  auto q = p->find(k);
  if (!q)
    throw std::invalid_argument(std::string("GRAB missing ") + k);
  return q;
}
at::Tensor numeric(const umr::Pickle &p) {
  if (!p->array)
    throw std::invalid_argument("GRAB expected numeric array");
  return umr::array_tensor(*p->array).to(at::kDouble);
}
std::string string(const umr::Pickle &p) {
  if (p->kind == umr::PickleValue::Kind::String)
    return p->text;
  if (p->array)
    return umr::unicode_scalar_text(*p->array);
  throw std::invalid_argument("GRAB expected string");
}
std::string text(const umr::Cache &c, const char *k,
                 const std::string &fallback) {
  auto *a = find(c, k);
  return a ? umr::unicode_scalar_text(*a) : fallback;
}
umr::Array as_array(at::Tensor t) { return umr::tensor_array(t); }
} // namespace
SmplxParams read_grab_body(const std::filesystem::path &sequence,
                           const std::filesystem::path &root,
                           std::optional<double> target) {
  auto base = root;
  if (base.empty())
    if (auto *env = std::getenv("EMR_GRAB_DIR"))
      base = env;
  if (!std::filesystem::is_directory(base))
    throw std::invalid_argument("GRAB directory not found: " + base.string());
  base = std::filesystem::weakly_canonical(base);
  auto rel = sequence;
  if (rel.extension() != ".npz")
    rel += ".npz";
  if (rel.is_absolute())
    rel = std::filesystem::weakly_canonical(rel).lexically_relative(base);
  for (auto &part : rel)
    if (part == "..")
      throw std::invalid_argument("sequence leaves GRAB root");
  auto c = umr::load_cache_fields(
      base / rel,
      {"body", "gender", "sbj_id", "framerate", "obj_name", "motion_intent"});
  auto *bodyarray = find(c, "body");
  if (!bodyarray)
    throw std::invalid_argument("GRAB missing body");
  auto body = object(*bodyarray);
  auto params = required(body, "params");
  auto trans = numeric(required(params, "transl"));
  if (trans.dim() != 2 || trans.size(1) != 3 || trans.size(0) == 0)
    throw std::invalid_argument("GRAB transl must be T x 3");
  auto full = numeric(required(params, "fullpose"));
  auto T = trans.size(0);
  if (full.numel() != T * 165)
    throw std::invalid_argument("GRAB fullpose must contain T x 55 x 3");
  full = full.reshape({T, 165});
  double fps = 120;
  if (auto *a = find(c, "framerate"))
    fps = umr::array_tensor(*a).item<double>();
  if (!std::isfinite(fps) || fps <= 0 ||
      (target && (!std::isfinite(*target) || *target <= 0)))
    throw std::invalid_argument("GRAB invalid fps");
  int64_t stride = 1;
  if (target && *target < fps) {
    double rounded = std::nearbyint(fps / *target);
    if (rounded < 1 || rounded > double(INT64_MAX))
      throw std::invalid_argument("GRAB invalid stride");
    stride = static_cast<int64_t>(rounded);
    if (std::abs(fps / stride - *target) > 1e-6)
      throw std::invalid_argument("cannot subsample GRAB by an integer stride");
  }
  auto vt = string(required(body, "vtemp"));
  std::replace(vt.begin(), vt.end(), '\\', '/');
  auto verts = load_raw_mesh_vertices(base / vt);
  auto tensor = at::empty({int64_t(verts.size()), 3}, at::kDouble);
  for (size_t j = 0; j < verts.size(); ++j)
    for (int d = 0; d < 3; ++d)
      tensor.data_ptr<double>()[j * 3 + d] = verts[j][d];
  SmplxParams out;
  auto p = full.slice(0, 0, T, stride).contiguous(),
       tr = trans.slice(0, 0, T, stride).contiguous();
  out.poses =
      Eigen::Map<decltype(out.poses)>(p.data_ptr<double>(), p.size(0), 165);
  out.translation = Eigen::Map<decltype(out.translation)>(tr.data_ptr<double>(),
                                                          tr.size(0), 3);
  out.betas.resize(0);
  out.gender = text(c, "gender", "male");
  out.fps = fps / stride;
  out.flat_hand_mean = true;
  out.floor_z = 0;
  out.template_vertices = as_array(tensor);
  if (auto expr = params->find("expression")) {
    auto e = numeric(expr);
    if (e.dim() != 2 || e.size(0) != T)
      throw std::invalid_argument("GRAB expression frame mismatch");
    out.expression = as_array(e.slice(0, 0, T, stride));
  }
  out.meta = umr::Value::object();
  auto s = [&](const char *k, const std::string &v) {
    out.meta.set(k, umr::Value::string(v));
  };
  s("format", "grab");
  s("dataset", "grab");
  s("source", rel.generic_string());
  s("source_root", "grab");
  s("vtemp", vt);
  s("subject", text(c, "sbj_id", rel.begin()->string()));
  s("object", text(c, "obj_name", ""));
  s("intent", text(c, "motion_intent", ""));
  out.meta.set("source_fps", umr::Value::floating(fps));
  out.meta.set("stride", umr::Value::integer(std::to_string(stride)));
  return out;
}
HumanMotion load_grab_body(const std::filesystem::path &s,
                           const std::filesystem::path &r,
                           std::optional<double> fps,
                           const std::filesystem::path &m) {
  auto models = m;
  if (models.empty())
    if (auto *env = std::getenv("EMR_BODY_MODELS_DIR"))
      models = env;
  if (models.empty())
    throw std::invalid_argument(
        "GRAB body requires model root or EMR_BODY_MODELS_DIR");
  return smplx_motion(read_grab_body(s, r, fps), models);
}
} // namespace htmr::emr::hoi
