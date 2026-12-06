#include "smplx_fit.hpp"
#include "bvh_io.hpp"
#include "umr/scipy_rotation.hpp"
#include <ATen/core/grad_mode.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <torch/csrc/autograd/autograd.h>
#include <torch/optim/lbfgs.h>
#if defined(HTMR_HUMOTO_SVML)
#include <immintrin.h>
extern "C" __m512d htmr_dataset_humoto_atan28_ha(__m512d, __m512d);
#endif
extern "C" float scipy_cblas_sdot64_(int64_t, const float *, int64_t,
                                     const float *, int64_t);
extern "C" double scipy_cblas_ddot64_(int64_t, const double *, int64_t,
                                      const double *, int64_t);
namespace htmr::emr::data {
namespace {
std::filesystem::path conversion_model_path(const std::filesystem::path &root) {
  return std::filesystem::is_directory(root)
      ? root / "smplx/SMPLX_NEUTRAL.npz" : root;
}
}
ConversionSmplxModel::ConversionSmplxModel(const std::filesystem::path &root,
    int num_betas, bool flat, at::Device device)
    : model_(conversion_model_path(root), device, "neutral", "smplx", num_betas),
      count_(model_.num_betas()), device_(device) {
  const auto opts = at::TensorOptions().dtype(at::kFloat).device(device_);
  auto left = at::zeros({45}, opts), right = at::zeros({45}, opts);
  if (!flat) {
    auto fields = umr::load_cache_fields(conversion_model_path(root),
                                        {"hands_meanl", "hands_meanr"});
    bool have_left = false, have_right = false;
    for (const auto &[key, value] : fields) {
      auto hand = umr::array_tensor(value).to(device_, at::kFloat).reshape({45});
      if (key == "hands_meanl") { left = hand; have_left = true; }
      if (key == "hands_meanr") { right = hand; have_right = true; }
    }
    if (!have_left || !have_right)
      throw std::invalid_argument("SMPL-X conversion model missing hand means");
  }
  mean_ = at::cat({at::zeros({75}, opts), left, right});
}
umr::BodyOutput ConversionSmplxModel::forward(at::Tensor betas, at::Tensor pose,
                                              at::Tensor translation) const {
  betas = betas.to(device_, at::kFloat); pose = pose.to(device_, at::kFloat);
  if (pose.dim() != 2 && pose.dim() != 3)
    throw std::invalid_argument("SMPL-X conversion pose dimensions");
  const int64_t batch = pose.size(0);
  if (pose.numel() != batch*165 || betas.dim()!=2 || betas.size(1)!=count_ ||
      (betas.size(0)!=1 && betas.size(0)!=batch))
    throw std::invalid_argument("SMPL-X conversion input dimensions");
  betas = betas.expand({batch,-1});
  if (!translation.defined()) translation = at::zeros({batch,3},betas.options());
  else translation = translation.to(device_,at::kFloat);
  auto full = pose.reshape({batch,165}) + mean_;
  return model_.forward_full_pose(betas, full, translation);
}
at::Tensor ConversionSmplxModel::limb_lengths(const at::Tensor &betas,
    const std::vector<std::pair<int,int>> &pairs) const {
  auto opts = at::TensorOptions().dtype(at::kFloat).device(device_);
  auto j = forward(betas,at::zeros({1,55,3},opts)).joints[0];
  std::vector<at::Tensor> lengths;
  for (auto [a,b] : pairs) lengths.push_back(at::linalg_vector_norm(j[a]-j[b]));
  return at::stack(lengths);
}
at::Tensor ConversionSmplxModel::fit_betas(const at::Tensor &target,
    const std::vector<std::pair<int,int>> &pairs,double reg) const {
  at::AutoGradMode enable(true);
  auto goal = target.to(device_,at::kFloat);
  if (goal.dim()!=1 || goal.numel()!=int64_t(pairs.size()) || !std::isfinite(reg) || reg<0)
    throw std::invalid_argument("SMPL-X fit target");
  auto b = at::zeros({1,count_},at::TensorOptions().dtype(at::kFloat).device(device_));
  b.set_requires_grad(true);
  torch::optim::LBFGS optimizer({b},torch::optim::LBFGSOptions(.5).max_iter(200).line_search_fn("strong_wolfe"));
  optimizer.step([&]() {
    optimizer.zero_grad();
    auto loss = (limb_lengths(b,pairs)-goal).pow(2).sum()+reg*b.pow(2).sum();
    torch::autograd::backward({loss}); return loss;
  });
  return b.detach();
}
RestPositions rest_positions(const std::filesystem::path &path) {
  auto b = parse_bvh(path); RestPositions out;
  std::vector<Eigen::Vector3d> p(b.names.size());
  for (size_t j=0;j<p.size();++j) {
    p[j]=b.offsets[j]*CM_TO_M;
    if (b.parents[j]>=0) p[j]+=p[b.parents[j]];
    out[b.names[j]]=p[j];
  }
  return out;
}
namespace {
#if defined(HTMR_HUMOTO_SVML)
__attribute__((target("avx512f"))) double numpy_atan2_vector(double y, double x) {
  alignas(64) double a[8]{}, b[8]{};
  a[0] = y; b[0] = x;
  _mm512_store_pd(a, htmr_dataset_humoto_atan28_ha(
      _mm512_load_pd(a), _mm512_load_pd(b)));
  return a[0];
}
#endif
double numpy_atan2(double y, double x) {
#if defined(HTMR_HUMOTO_SVML)
  if (__builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512dq") &&
      __builtin_cpu_supports("avx512bw") && __builtin_cpu_supports("avx512vl"))
    return numpy_atan2_vector(y, x);
#endif
  return std::atan2(y, x);
}
Eigen::Matrix3d directions_rotation(const Eigen::Vector3d &a,const Eigen::Vector3d &b) {
  Eigen::Vector3d v=a.cross(b);
  double n=std::sqrt(scipy_cblas_ddot64_(3,v.data(),1,v.data(),1));
  if(n<1e-9) return Eigen::Matrix3d::Identity();
  double angle=numpy_atan2(n,scipy_cblas_ddot64_(3,a.data(),1,b.data(),1));
  Eigen::Vector3d rv=(v/n)*angle;
  angle=std::sqrt((rv[0]*rv[0]+rv[1]*rv[1])+rv[2]*rv[2]);
  double scale=angle<=1e-3 ? .5-angle*angle/48+std::pow(angle,4)/3840 : std::sin(angle/2)/angle;
  double x=scale*rv[0],y=scale*rv[1],z=scale*rv[2],w=std::cos(angle/2);
  double xx=x*x,yy=y*y,zz=z*z,ww=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;
  Eigen::Matrix3d out;out<<xx-yy-zz+ww,2*(xy-zw),2*(xz+yw),
    2*(xy+zw),-xx+yy-zz+ww,2*(yz-xw),2*(xz-yw),2*(yz+xw),-xx-yy+zz+ww;
  return out;
}
}
Eigen::Matrix3d min_rotation(const Eigen::Vector3d &a,const Eigen::Vector3d &b) {
  double an=std::sqrt(scipy_cblas_ddot64_(3,a.data(),1,a.data(),1));
  double bn=std::sqrt(scipy_cblas_ddot64_(3,b.data(),1,b.data(),1));
  return directions_rotation(a/an,b/bn);
}
Eigen::Matrix3d min_rotation_float32(const Eigen::Vector3f &a,const Eigen::Vector3d &b) {
  // np.linalg.norm(float32_vector) calls float32 BLAS dot, then sqrt.
  // Scalar products followed by float32 adds differ by an ULP on real hips.
  float an=std::sqrt(scipy_cblas_sdot64_(3,a.data(),1,a.data(),1));
  double bn=std::sqrt(scipy_cblas_ddot64_(3,b.data(),1,b.data(),1));
  Eigen::Vector3d normalized;
  for(int k=0;k<3;++k)normalized[k]=double(float(a[k]/an));
  return directions_rotation(normalized,b/bn);
}
Eigen::Vector3d matrix_rotvec(const Eigen::Matrix3d &m) {
  Eigen::Matrix<double,3,3,Eigen::RowMajor> r=m;
  auto q=umr::scipy_matrix_quaternion_wxyz(r.data());
  if(q[0]<0 || (q[0]==0 && (q[1]<0 || (q[1]==0 && (q[2]<0 || (q[2]==0 && q[3]<0))))))
    for(auto &v:q) v=-v;
  double angle=2*std::atan2(std::sqrt(q[1]*q[1]+q[2]*q[2]+q[3]*q[3]),q[0]);
  double scale=angle<=1e-3 ? 2+angle*angle/12+7*std::pow(angle,4)/2880 : angle/std::sin(angle/2);
  return {scale*q[1],scale*q[2],scale*q[3]};
}
double percentile(std::vector<double> a,double p) {
  if(a.empty()) throw std::invalid_argument("percentile of empty data");
  std::sort(a.begin(),a.end()); double idx=(a.size()-1)*(p/100.);
  auto i=size_t(std::floor(idx)); double f=idx-i;
  if(i+1==a.size()) return a[i];
  double d=a[i+1]-a[i]; return f>=.5 ? a[i+1]-d*(1-f) : a[i]+d*f;
}
double decimal_round(double x,int places) {
  // Decimal formatting rounds the actual binary float, as Python round does.
  std::ostringstream s; s<<std::fixed<<std::setprecision(places)<<x; return std::stod(s.str());
}
std::string python_json(const nlohmann::json &j) {
  auto src=j.dump(-1,' ',true); std::string out; bool quoted=false,escaped=false;
  for(char c:src) { out+=c; if(escaped){escaped=false;continue;}
    if(quoted && c=='\\'){escaped=true;continue;} if(c=='"')quoted=!quoted;
    if(!quoted && (c==',' || c==':'))out+=' ';
  } return out;
}
} // namespace htmr::emr::data
