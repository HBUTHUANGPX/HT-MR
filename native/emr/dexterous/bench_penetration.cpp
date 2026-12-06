// Native counterpart of human/penetration_fix.py. All optimization runs in
// ATen autograd; the mesh grid uses the existing ObjectSDFGrid implementation.
#include "bench_penetration.hpp"
#include "surface_grid.hpp"
#include "umr/smplx.hpp"
#include <ATen/ATen.h>
#include <ATen/core/grad_mode.h>
#include <ATen/TensorIndexing.h>
#include <torch/csrc/autograd/autograd.h>
#include <openssl/evp.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <limits>
#include <list>
#include <mutex>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <sys/file.h>
#include <unistd.h>

namespace htmr::emr {
namespace {
using at::indexing::Slice;
using Clock = std::chrono::steady_clock;
using GridPtr = std::shared_ptr<const HandSurfaceGrid>;
void need(bool ok, const char *message) {
  if (!ok)
    throw std::invalid_argument(message);
}
void validate(const DexterousPenetrationFixSettings &s) {
  for (double v : {s.tolerance_m, s.keep_m, s.w_pen, s.w_keep, s.w_rot,
                   s.w_transl, s.w_smooth, s.grid_margin_m})
    need(std::isfinite(v) && v >= 0., "penetration fix: invalid setting");
  need(std::isfinite(s.lr) && s.lr >= 0. && std::isfinite(s.grid_m) &&
           s.grid_m > 0. && s.iters >= 0 && s.surface_samples > 0,
       "penetration fix: invalid iteration/grid setting");
}
size_t grid_size(const HandSurfaceGrid &g) {
  size_t count = 1;
  for (int j = 0; j < 3; ++j) {
    need(g.shape[j] >= 2 &&
             count <= std::numeric_limits<size_t>::max() / size_t(g.shape[j]),
         "penetration fix: invalid grid dimensions");
    count *= size_t(g.shape[j]);
  }
  return count;
}
void validate(const HandSurfaceGrid &g) {
  need(g.origin.allFinite() && std::isfinite(g.spacing) && g.spacing > 0. &&
           grid_size(g) == g.values.size(),
       "penetration fix: invalid SDF grid");
  for (float v : g.values)
    need(std::isfinite(v), "penetration fix: nonfinite SDF grid");
}
at::Tensor tensor(const hoi::ManoMatrix &m, at::ScalarType dtype) {
  return at::from_blob(const_cast<double *>(m.data()), {m.rows(), m.cols()},
                       at::kDouble)
      .to(dtype)
      .clone();
}
hoi::ManoMatrix matrix(const at::Tensor &input) {
  auto t = input.detach().to(at::kDouble).contiguous();
  return Eigen::Map<const hoi::ManoMatrix>(t.data_ptr<double>(), t.size(0),
                                          t.size(1));
}

// Preserve the Python sampler's eight additions and c*wx*wy*wz order. Using
// grid_sample or differentiating the scalar surface sampler changes gradients.
class Sampler {
  at::Tensor origin_, upper_, values_;
  double spacing_;
  at::ScalarType dtype_;

public:
  Sampler(const HandSurfaceGrid &grid, at::ScalarType dtype)
      : spacing_(grid.spacing), dtype_(dtype) {
    validate(grid);
    auto opts = at::TensorOptions().dtype(dtype);
    origin_ = at::tensor({grid.origin[0], grid.origin[1], grid.origin[2]}, opts);
    upper_ = at::tensor({double(grid.shape[0]), double(grid.shape[1]),
                          double(grid.shape[2])}, opts) -
             1.0001;
    values_ = at::from_blob(const_cast<float *>(grid.values.data()),
                           {grid.shape[0], grid.shape[1], grid.shape[2]},
                           at::kFloat)
                  .to(dtype);
  }
  at::Tensor operator()(const at::Tensor &p) const {
    auto g = (p - origin_) / spacing_;
    g = at::minimum(at::clamp_min(g, 0.), upper_);
    auto i0 = at::floor(g).to(at::kLong);
    auto w = g - i0.to(dtype_);
    auto x0 = i0.select(-1, 0), y0 = i0.select(-1, 1),
         z0 = i0.select(-1, 2);
    auto out = at::zeros_like(x0, p.options());
    for (int dx = 0; dx < 2; ++dx)
      for (int dy = 0; dy < 2; ++dy)
        for (int dz = 0; dz < 2; ++dz) {
          auto c = values_.index({x0 + dx, y0 + dy, z0 + dz});
          auto wx = dx ? w.select(-1, 0) : 1 - w.select(-1, 0);
          auto wy = dy ? w.select(-1, 1) : 1 - w.select(-1, 1);
          auto wz = dz ? w.select(-1, 2) : 1 - w.select(-1, 2);
          out = out + c * wx * wy * wz;
        }
    return out;
  }
};

// CPU torch.optim.Adam's single-tensor path (no weight decay): lerp_ for the
// first moment, mul_/addcmul_ for the second, then bias-corrected addcdiv_.
class Adam {
  std::array<at::Tensor, 3> parameters_, average_, square_;
  int step_ = 0;

public:
  explicit Adam(std::array<at::Tensor, 3> parameters)
      : parameters_(std::move(parameters)) {
    for (size_t j = 0; j < parameters_.size(); ++j) {
      average_[j] = at::zeros_like(parameters_[j]);
      square_[j] = at::zeros_like(parameters_[j]);
    }
  }
  void zero_grad() {
    for (auto &p : parameters_)
      p.mutable_grad() = at::Tensor();
  }
  void step(double lr) {
    at::NoGradGuard no_grad;
    constexpr double beta1 = .9, beta2 = .999, eps = 1e-8;
    ++step_;
    const double step_size = lr / (1. - std::pow(beta1, double(step_)));
    const double correction = std::pow(1. - std::pow(beta2, double(step_)), .5);
    for (size_t j = 0; j < parameters_.size(); ++j) {
      auto grad = parameters_[j].grad();
      need(grad.defined(), "penetration fix: missing MANO gradient");
      average_[j].lerp_(grad, 1. - beta1);
      square_[j].mul_(beta2).addcmul_(grad, grad, 1. - beta2);
      auto denom = (square_[j].sqrt() / correction).add_(eps);
      parameters_[j].addcdiv_(average_[j], denom, -step_size);
    }
  }
};
at::Tensor d2(const at::Tensor &x) {
  auto t = x.size(0);
  if (t <= 2)
    return x.slice(0, 0, 0);
  auto tail = x.slice(0, 2);
  auto middle = 2 * x.slice(0, 1, t - 1);
  auto difference = tail - middle;
  return difference + x.slice(0, 0, t - 2);
}

// NumPy median keeps the source floating precision (including its even-count
// midpoint); percentile's scalar weight follows NumPy's weak-scalar casting.
at::Tensor numpy_median(const at::Tensor &x) {
  auto sorted = std::get<0>(x.detach().flatten().sort());
  auto n = sorted.numel();
  return n % 2 ? sorted[n / 2]
               : sorted.slice(0, n / 2 - 1, n / 2 + 1).mean();
}
double percentile95(const at::Tensor &x) {
  auto sorted = std::get<0>(x.detach().flatten().sort());
  double index = (sorted.numel() - 1) * .95;
  int64_t lo = int64_t(std::floor(index)), hi = int64_t(std::ceil(index));
  double weight = index - lo;
  auto delta = sorted[hi] - sorted[lo];
  return (weight >= .5 ? sorted[hi] - delta * (1. - weight)
                        : sorted[lo] + delta * weight).item<double>();
}
double numpy_degrees(const at::Tensor &value) {
  // np.degrees uses 180/NPY_PI in the input precision, whereas torch.rad2deg
  // casts a precomputed double factor. They differ by one float32 ULP.
  if (value.scalar_type() == at::kFloat)
    return value.item<float>() * (180.f / std::numbers::pi_v<float>);
  return value.item<double>() * (180. / std::numbers::pi_v<double>);
}

std::string repr(double x) {
  char buffer[64];
  auto result = std::to_chars(buffer, buffer + sizeof(buffer), x);
  need(result.ec == std::errc{}, "penetration fix: grid key formatting");
  std::string out(buffer, result.ptr);
  if (out.find_first_of(".eE") == std::string::npos)
    out += ".0";
  return out;
}
std::string grid_key(const HandMesh &mesh,
                     const DexterousPenetrationFixSettings &s) {
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> hash(EVP_MD_CTX_new(),
                                                            EVP_MD_CTX_free);
  need(hash && EVP_DigestInit_ex(hash.get(), EVP_sha1(), nullptr) == 1,
       "penetration fix: SDF digest initialization");
  auto add = [&](const void *data, size_t bytes) {
    need(!bytes || EVP_DigestUpdate(hash.get(), data, bytes) == 1,
         "penetration fix: SDF digest update");
  };
  // Same contiguous float64 vertex / int64 face arrays and sorted keyword
  // repr as ObjectSDFGrid.cached; native can read existing reference NPZs.
  for (const auto &p : mesh.vertices)
    for (int j = 0; j < 3; ++j) {
      double v = p[j];
      add(&v, sizeof(v));
    }
  for (const auto &f : mesh.faces)
    for (int j = 0; j < 3; ++j) {
      int64_t v = f[j];
      add(&v, sizeof(v));
    }
  std::string kwargs = "[('margin', " + repr(s.grid_margin_m) +
                       "), ('spacing', " + repr(s.grid_m) +
                       "), ('surface_samples', " +
                       std::to_string(s.surface_samples) + ")]";
  add(kwargs.data(), kwargs.size());
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int size = 0;
  need(EVP_DigestFinal_ex(hash.get(), digest, &size) == 1,
       "penetration fix: SDF digest finalization");
  std::ostringstream out;
  for (unsigned int j = 0; j < size; ++j)
    out << std::hex << std::setw(2) << std::setfill('0') << int(digest[j]);
  return out.str().substr(0, 20);
}
GridPtr read_grid(const std::filesystem::path &path) {
  auto fields = umr::load_cache_fields(path, {"origin", "spacing", "values"});
  auto get = [&](const char *name) {
    for (const auto &[key, array] : fields)
      if (key == name)
        return umr::array_tensor(array);
    throw std::invalid_argument(std::string("penetration fix: SDF missing ") +
                                name);
  };
  auto origin = get("origin").to(at::kDouble).contiguous();
  auto spacing = get("spacing").to(at::kDouble);
  auto values = get("values").to(at::kFloat).contiguous();
  need(origin.sizes() == at::IntArrayRef({3}) && spacing.numel() == 1 &&
           values.dim() == 3,
       "penetration fix: SDF cache shape");
  auto grid = std::make_shared<HandSurfaceGrid>();
  grid->origin = Eigen::Map<const Eigen::Vector3d>(origin.data_ptr<double>());
  grid->spacing = spacing.item<double>();
  for (int j = 0; j < 3; ++j) {
    need(values.size(j) <= std::numeric_limits<int>::max(),
         "penetration fix: SDF cache dimensions");
    grid->shape[j] = int(values.size(j));
  }
  grid->values.assign(values.data_ptr<float>(),
                       values.data_ptr<float>() + values.numel());
  validate(*grid);
  return grid;
}
void store_grid(const std::filesystem::path &path, const HandSurfaceGrid &grid) {
  auto origin = at::tensor({grid.origin[0], grid.origin[1], grid.origin[2]},
                            at::kDouble);
  auto spacing = at::scalar_tensor(grid.spacing, at::kDouble);
  auto values = at::from_blob(const_cast<float *>(grid.values.data()),
                              {grid.shape[0], grid.shape[1], grid.shape[2]},
                              at::kFloat);
  static std::atomic<uint64_t> serial{0};
  auto tmp = path;
  tmp += ".tmp" + std::to_string(getpid()) + "_" +
         std::to_string(serial.fetch_add(1)) + ".npz";
  try {
    umr::save_cache(tmp, {{"origin", umr::tensor_array(origin)},
                          {"spacing", umr::tensor_array(spacing)},
                          {"values", umr::tensor_array(values)}}, true);
    std::filesystem::rename(tmp, path);
  } catch (...) {
    std::error_code ec;
    std::filesystem::remove(tmp, ec);
    throw;
  }
}
class BuildLock {
  int fd_ = -1;

public:
  explicit BuildLock(const std::filesystem::path &path) {
    fd_ = ::open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (fd_ < 0)
      throw std::runtime_error("penetration fix: cannot open SDF build lock");
    if (::flock(fd_, LOCK_EX) != 0) {
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error("penetration fix: cannot lock SDF build");
    }
  }
  ~BuildLock() {
    if (fd_ >= 0)
      ::close(fd_);
  }
  BuildLock(const BuildLock &) = delete;
  BuildLock &operator=(const BuildLock &) = delete;
};
GridPtr cached_grid(const HandMesh &mesh,
                     const DexterousPenetrationFixSettings &s,
                     const std::filesystem::path &cache_dir, bool fast) {
  HandSurfaceGridOptions options;
  options.spacing = s.grid_m;
  options.margin = s.grid_margin_m;
  options.surface_samples = s.surface_samples;
  if (cache_dir.empty() && !fast)
    return std::make_shared<HandSurfaceGrid>(build_hand_surface_grid(mesh, options));
  auto key = grid_key(mesh, s);
  auto path = cache_dir.empty() ? std::filesystem::path{}
                               : cache_dir / ("sdf_" + key + ".npz");
  std::string memo_key = path.empty() ? key : std::filesystem::absolute(path).string();
  static std::mutex mutex;
  static std::list<std::pair<std::string, GridPtr>> memo;
  if (fast) {
    std::lock_guard guard(mutex);
    auto hit = std::find_if(memo.begin(), memo.end(),
                            [&](const auto &v) { return v.first == memo_key; });
    if (hit != memo.end()) {
      auto grid = hit->second;
      memo.splice(memo.begin(), memo, hit);
      return grid;
    }
  }
  auto build = [&]() -> GridPtr {
    if (!path.empty() && std::filesystem::is_regular_file(path))
      return read_grid(path);
    auto grid = std::make_shared<HandSurfaceGrid>(build_hand_surface_grid(mesh, options));
    if (!path.empty())
      store_grid(path, *grid);
    return grid;
  };
  GridPtr grid;
  if (!path.empty()) {
    std::filesystem::create_directories(cache_dir);
    if (fast) {
      BuildLock lock(path.string() + ".lock");
      grid = build();
    } else {
      grid = build();
    }
  } else {
    grid = build();
  }
  if (fast) {
    std::lock_guard guard(mutex);
    memo.remove_if([&](const auto &v) { return v.first == memo_key; });
    memo.emplace_front(memo_key, grid);
    if (memo.size() > 8)
      memo.pop_back();
  }
  return grid;
}
} // namespace

umr::Value DexterousPenetrationFixSettings::to_value() const {
  auto out = umr::Value::object();
  for (const auto &[name, value] :
       {std::pair{"tolerance_m", tolerance_m}, {"keep_m", keep_m},
        {"w_pen", w_pen}, {"w_keep", w_keep}, {"w_rot", w_rot},
        {"w_transl", w_transl}, {"w_smooth", w_smooth}})
    out.set(name, umr::Value::floating(value));
  out.set("iters", umr::Value::integer(std::to_string(iters)));
  out.set("lr", umr::Value::floating(lr));
  out.set("grid_m", umr::Value::floating(grid_m));
  out.set("grid_margin_m", umr::Value::floating(grid_margin_m));
  out.set("surface_samples", umr::Value::integer(std::to_string(surface_samples)));
  return out;
}

DexterousPenetrationFixResult apply_dexterous_penetration_fix(
    const hoi::NativeManoModel &model, const hoi::ManoParameters &parameters,
    const std::vector<Eigen::Matrix4d> &object_poses,
    const HandSurfaceGrid &grid, const DexterousPenetrationFixSettings &st) {
  validate(st);
  const auto start = Clock::now();
  at::AutoGradMode enable_grad(true);
  auto t = parameters.global_orient.rows();
  need(t > 0 && parameters.global_orient.cols() == 3 &&
           parameters.hand_pose.rows() == t && parameters.hand_pose.cols() == 45 &&
           parameters.translation.rows() == t && parameters.translation.cols() == 3 &&
           parameters.global_orient.allFinite() && parameters.hand_pose.allFinite() &&
           parameters.translation.allFinite(),
       "penetration fix: expected finite MANO [T,3]/[T,45]/[T,3]");
  need(object_poses.empty() || object_poses.size() == 1 ||
           object_poses.size() == size_t(t),
       "penetration fix: object pose frame count");
  const auto dtype = model.precision() == hoi::ManoPrecision::Float32
                         ? at::kFloat : at::kDouble;
  auto go = tensor(parameters.global_orient, dtype);
  auto hp = tensor(parameters.hand_pose, dtype);
  auto tr = tensor(parameters.translation, dtype);
  // Reference fix_penetration always uses zero betas: the subject's shape is
  // already in the personalized MANO template.
  auto betas = at::zeros({t, model.num_betas()}, go.options());
  auto poses = at::empty({t, 4, 4}, at::kDouble);
  auto ptr = poses.data_ptr<double>();
  for (int64_t f = 0; f < t; ++f) {
    Eigen::Matrix4d p = object_poses.empty()
                            ? Eigen::Matrix4d::Identity()
                            : object_poses[object_poses.size() == 1 ? 0 : f];
    need(p.allFinite(), "penetration fix: nonfinite object pose");
    for (int row = 0; row < 4; ++row)
      for (int col = 0; col < 4; ++col)
        *ptr++ = p(row, col);
  }
  // Keep the same noncontiguous strides as torch.as_tensor(P[:,:3,:3]).
  auto rt = poses.index({Slice(), Slice(0, 3), Slice(0, 3)}).to(dtype);
  auto to = poses.index({Slice(), Slice(0, 3), 3}).to(dtype);
  Sampler sample(grid, dtype);
  auto verts = [&](const at::Tensor &d_go, const at::Tensor &d_hp,
                    const at::Tensor &d_tr) {
    auto v = model.vertices(go + d_go, hp + d_hp, tr + d_tr / 1000., betas);
    return at::einsum("tij,tvi->tvj", {rt, v - to.unsqueeze(1)});
  };
  at::Tensor sd0;
  {
    at::NoGradGuard no_grad;
    sd0 = sample(verts(at::zeros_like(go), at::zeros_like(hp),
                       at::zeros_like(tr))) * 1000.;
  }
  auto keep_mask = (sd0 <= st.keep_m * 1000.).to(dtype);
  auto d_go = at::zeros_like(go).set_requires_grad(true);
  auto d_hp = at::zeros_like(hp).set_requires_grad(true);
  auto d_tr = at::zeros_like(tr).set_requires_grad(true);
  Adam optimizer({d_go, d_hp, d_tr});
  const double tolerance = st.tolerance_m * 1000., keep = st.keep_m * 1000.;
  for (int iteration = 0; iteration < st.iters; ++iteration) {
    optimizer.zero_grad();
    auto sd = sample(verts(d_go, d_hp, d_tr)) * 1000.;
    auto pen = at::relu(-sd - tolerance);
    auto sep = at::relu(sd - keep) * keep_mask;
    // Python evaluates each loss branch left-to-right. The construction order
    // also determines how autograd accumulates gradients at shared offsets.
    auto loss = st.w_pen * pen.pow(2).sum();
    auto keep_loss = st.w_keep * sep.pow(2).sum();
    loss = loss + keep_loss;
    auto wrist = d_go.pow(2).sum();
    auto fingers = d_hp.pow(2).sum();
    auto rotation_loss = st.w_rot * (wrist + fingers);
    loss = loss + rotation_loss;
    auto translation_loss = st.w_transl * d_tr.pow(2).sum();
    loss = loss + translation_loss;
    auto smooth = d2(d_go).pow(2).sum();
    auto finger_smooth = d2(d_hp).pow(2).sum();
    smooth = smooth + finger_smooth;
    auto translation_smooth = d2(d_tr).pow(2).sum();
    smooth = smooth + translation_smooth;
    loss = (loss + st.w_smooth * smooth) / t;
    torch::autograd::backward({loss});
    optimizer.step(st.lr);
  }
  at::NoGradGuard no_grad;
  auto sd = sample(verts(d_go, d_hp, d_tr)) * 1000.;
  auto before = at::clamp_min(-sd0, 0.).amax(1);
  auto after = at::clamp_min(-sd, 0.).amax(1);
  need(at::isfinite(sd).all().item<bool>(),
       "penetration fix: optimization produced nonfinite distances");
  DexterousPenetrationFixResult out;
  out.parameters = parameters;
  out.parameters.global_orient = matrix(go + d_go);
  out.parameters.hand_pose = matrix(hp + d_hp);
  out.parameters.translation = matrix(tr + d_tr / 1000.);
  if (out.parameters.betas.size())
    out.parameters.betas.setZero();
  out.report = st.to_value();
  auto add = [&](const char *name, double value) {
    out.report.set(name, umr::Value::floating(value));
  };
  out.report.set("frames", umr::Value::integer(std::to_string(t)));
  add("seconds", std::chrono::duration<double>(Clock::now() - start).count());
  add("max_depth_mm_median_before", numpy_median(before).item<double>());
  add("max_depth_mm_median_after", numpy_median(after).item<double>());
  add("max_depth_mm_p95_before", percentile95(before));
  add("max_depth_mm_p95_after", percentile95(after));
  add("rotation_offset_deg_median",
      numpy_degrees(numpy_median(at::norm(d_go.detach(), 2, {1}, false))));
  add("finger_offset_deg_median",
      numpy_degrees(numpy_median(d_hp.detach().abs().amax(1))));
  add("translation_offset_mm_median",
      numpy_median(at::norm(d_tr.detach(), 2, {1}, false)).item<double>());
  out.sequence = model.forward(out.parameters);
  out.rest = model.flat_rest();
  return out;
}

DexterousPenetrationFixResult apply_dexterous_penetration_fix(
    const std::filesystem::path &model_path, const hoi::ManoOptions &options,
    const hoi::ManoParameters &parameters, const HandObjectBody &object,
    const DexterousPenetrationFixSettings &settings,
    const std::filesystem::path &cache_dir, bool fast_prep) {
  validate(settings);
  need(!options.use_pca || options.num_pca_components == 45,
       "penetration fix: requires full MANO hand pose");
  hoi::NativeManoModel model(model_path, options);
  auto grid = cached_grid(object.mesh, settings, cache_dir, fast_prep);
  return apply_dexterous_penetration_fix(model, parameters, object.poses,
                                         *grid, settings);
}
} // namespace htmr::emr
