// Dataset production profile: original ambient ATen reductions.
// Kept within adapter ownership; historical shared local1 loader is unchanged.
// Native ATen operation sequence of EMR human/smplx.py at 67ad41c.
#include "dataset_inputs.hpp"
#include "umr/smplx.hpp"
#include <ATen/TensorIndexing.h>
#include <ATen/core/grad_mode.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
using at::indexing::Slice;
const umr::Array &field(const umr::Cache &c, const std::string &key) {
  for (const auto &[k, a] : c)
    if (k == key)
      return a;
  throw std::invalid_argument("SMPL-X model missing " + key);
}
at::Tensor tensor(const umr::Cache &c, const std::string &key,
                  bool numpy_float32 = true) {
  auto t = umr::array_tensor(field(c, key));
  if (numpy_float32)
    t = t.to(at::kFloat);
  return t.to(at::kDouble);
}
at::Tensor rodrigues(const at::Tensor &v) {
  auto angle = at::norm(v + 1e-8, 2, {1}, true), direction = v / angle;
  auto cosine = at::cos(angle).unsqueeze(1), sine = at::sin(angle).unsqueeze(1);
  auto x = direction.slice(1, 0, 1), y = direction.slice(1, 1, 2),
       z = direction.slice(1, 2, 3),
       zero = at::zeros({v.size(0), 1}, v.options());
  auto K = at::cat({zero, -z, y, z, zero, -x, -y, x, zero}, 1)
               .view({v.size(0), 3, 3});
  return at::eye(3, v.options()).unsqueeze(0) + sine * K +
         (1 - cosine) * at::bmm(K, K);
}
Eigen::Matrix3d scipy_rotvec(const double *v) {
  const double angle = std::sqrt((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]);
  double (*volatile sine)(double) = std::sin;
  double (*volatile cosine)(double) = std::cos;
  const double scale = angle <= 1e-3 ? .5 - angle * angle / 48 +
                                           angle * angle * angle * angle / 3840
                                     : sine(angle / 2) / angle;
  const double x = scale * v[0], y = scale * v[1], z = scale * v[2],
               w = cosine(angle / 2), xx = x * x, yy = y * y, zz = z * z,
               ww = w * w, xy = x * y, zw = z * w, xz = x * z, yw = y * w,
               yz = y * z, xw = x * w;
  Eigen::Matrix3d R;
  R << xx - yy - zz + ww, 2 * (xy - zw), 2 * (xz + yw), 2 * (xy + zw),
      -xx + yy - zz + ww, 2 * (yz - xw), 2 * (xz - yw), 2 * (yz + xw),
      -xx - yy + zz + ww;
  return R;
}
} // namespace
HumanMotion dataset_smplx_motion(const SmplxParams &p,
                                 const std::filesystem::path &root, int batch) {
  at::NoGradGuard guard;
  const int64_t frames = p.poses.rows();
  if (batch <= 0 || frames <= 0 || p.poses.cols() != 165 ||
      p.translation.rows() != frames || p.translation.cols() != 3)
    throw std::invalid_argument("SMPL-X pose/translation/batch dimensions");
  std::string gender = p.gender;
  std::transform(gender.begin(), gender.end(), gender.begin(),
                 [](unsigned char c) { return std::toupper(c); });
  auto model_path = root / "smplx" / ("SMPLX_" + gender + ".npz");
  auto c = umr::load_cache(model_path);
  auto dirs = tensor(c, "shapedirs"), regressor = tensor(c, "J_regressor");
  auto base = p.template_vertices
                  ? umr::array_tensor(*p.template_vertices).to(at::kDouble)
                  : tensor(c, "v_template");
  if (dirs.dim() != 3 || dirs.size(1) != 3 || base.dim() != 2 ||
      base.size(0) != dirs.size(0) || base.size(1) != 3 ||
      regressor.dim() != 2 || regressor.size(0) != 55 ||
      regressor.size(1) != base.size(0))
    throw std::invalid_argument("SMPL-X model array dimensions");
  const int64_t num_betas = std::max<int64_t>(p.betas.size(), 1),
                available = dirs.size(2) < 300 ? 10 : 300;
  if (num_betas > available)
    throw std::invalid_argument("SMPL-X beta count exceeds model shape space");
  auto options = at::TensorOptions().dtype(at::kDouble);
  auto beta = at::zeros({1, num_betas}, options);
  for (int64_t i = 0; i < p.betas.size(); ++i)
    beta.data_ptr<double>()[i] = p.betas[i];
  // np.array's dtype conversion packs a sliced last dimension before Torch
  // construction.
  auto shape_dirs = dirs.slice(2, 0, num_betas).contiguous();
  auto shaped =
      base.unsqueeze(0) + at::einsum("bl,mkl->bmk", {beta, shape_dirs});
  auto rest = at::einsum("bik,ji->bjk", {shaped, regressor})[0];
  auto parents =
      tensor(c, "kintree_table").select(0, 0).to(at::kLong).contiguous();
  parents[0] = -1;
  if (parents.numel() != 55)
    throw std::invalid_argument("SMPL-X parent count");
  auto mean = at::zeros({55, 3}, options);
  if (!p.flat_hand_mean) {
    mean.slice(0, 25, 40).copy_(
        tensor(c, "hands_meanl", false).reshape({15, 3}));
    mean.slice(0, 40, 55).copy_(
        tensor(c, "hands_meanr", false).reshape({15, 3}));
  }
  at::Tensor expression_joints;
  if (p.expression) {
    auto expression = umr::array_tensor(*p.expression).to(at::kDouble);
    if (expression.dim() != 2 || expression.size(0) != frames)
      throw std::invalid_argument("SMPL-X expression dimensions");
    if (expression.ne(0).any().item<bool>()) {
      const int64_t start = dirs.size(2) < 400 ? 10 : 300,
                    n = std::min<int64_t>(expression.size(1), 10);
      auto expr_dirs = dirs.slice(2, start, start + n).contiguous();
      auto jx = at::einsum("jv,vck->jck", {regressor, expr_dirs});
      expression_joints =
          at::einsum("jck,tk->tjc", {jx, expression.slice(1, 0, n)});
    }
  }
  HumanMotion out;
  out.human_model = "smplx";
  out.fps = p.fps;
  out.floor_z = p.floor_z;
  out.joint_names = smplx_joint_names();
  out.rest_ground = shaped.index({0, Slice(), 1}).min().item<double>();
  auto rest_c = rest.contiguous();
  for (int j = 0; j < 55; ++j) {
    int parent = parents.data_ptr<int64_t>()[j];
    if (parent >= j || parent < -1)
      throw std::invalid_argument("SMPL-X parent ordering");
    out.parents.push_back(parent);
    out.rest_positions.emplace_back(rest_c.data_ptr<double>()[j * 3],
                                    rest_c.data_ptr<double>()[j * 3 + 1],
                                    rest_c.data_ptr<double>()[j * 3 + 2]);
  }
  out.positions.resize(frames * 55);
  out.rotations.resize(frames * 55);
  for (int64_t first = 0; first < frames; first += batch) {
    const int64_t n = std::min<int64_t>(batch, frames - first);
    auto pose =
        at::from_blob(const_cast<double *>(p.poses.data() + first * 165),
                      {n, 55, 3}, options) +
        mean;
    auto local = rodrigues(pose.reshape({-1, 3})).reshape({n, 55, 3, 3});
    auto joints = rest.expand({n, -1, -1});
    if (expression_joints.defined())
      joints = joints + expression_joints.slice(0, first, first + n);
    joints = joints.contiguous().unsqueeze(-1);
    auto relative = joints.clone();
    relative.slice(1, 1, 55).sub_(
        joints.index_select(1, parents.slice(0, 1, 55)));
    auto transforms = at::cat({at::constant_pad_nd(local.reshape({-1, 3, 3}),
                                                   {0, 0, 0, 1}, 0),
                               at::constant_pad_nd(relative.reshape({-1, 3, 1}),
                                                   {0, 0, 0, 1}, 1)},
                              2)
                          .reshape({n, 55, 4, 4});
    std::vector<at::Tensor> chain{transforms.select(1, 0)};
    for (int j = 1; j < 55; ++j)
      chain.push_back(
          at::matmul(chain.at(out.parents[j]), transforms.select(1, j)));
    auto world = at::stack(chain, 1);
    auto translation =
        at::from_blob(const_cast<double *>(p.translation.data() + first * 3),
                      {n, 3}, options);
    auto position = (world.index({Slice(), Slice(), Slice(0, 3), 3}) +
                     translation.unsqueeze(1))
                        .contiguous();
    auto full_pose = pose.contiguous();
    for (int64_t t = 0; t < n; ++t)
      for (int j = 0; j < 55; ++j) {
        const auto i = (first + t) * 55 + j;
        const double *xyz = position.data_ptr<double>() + (t * 55 + j) * 3;
        out.positions[i] = {xyz[0], xyz[1], xyz[2]};
        auto R = scipy_rotvec(full_pose.data_ptr<double>() + (t * 55 + j) * 3);
        int parent = out.parents[j];
        if (parent < 0)
          out.rotations[i] = R;
        else {
          const auto &a = out.rotations[(first + t) * 55 + parent];
          for (int x = 0; x < 3; ++x)
            for (int y = 0; y < 3; ++y) {
              double sum = 0.;
              for (int k = 0; k < 3; ++k)
                sum = std::fma(a(x, k), R(k, y), sum);
              out.rotations[i](x, y) = sum;
            }
        }
      }
  }
  out.meta = p.meta;
  out.meta.set("gender", umr::Value::string(p.gender));
  out.meta.set("num_betas",
               umr::Value::integer(std::to_string(p.betas.size())));
  out.meta.set("flat_hand_mean", umr::Value::logical(p.flat_hand_mean));
  out.meta.set("subject_template",
               umr::Value::logical(p.template_vertices.has_value()));
  out.validate();
  return out;
}
} // namespace htmr::emr::hoi
