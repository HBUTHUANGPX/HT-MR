#include "hand_initialization.hpp"
#include "umr/aten_runtime.hpp"
#include <ATen/ATen.h>
#include <unordered_map>
#include <stdexcept>
#include <numbers>
namespace htmr::emr {
namespace {
using at::indexing::Slice;
at::Tensor rotation(const at::Tensor& w) {
  auto s=(w*w).sum(-1), small=s<1e-6;
  auto safe=at::where(small,at::ones_like(s),s), theta=safe.sqrt();
  auto a=at::where(small,1.0-s/6.0+s.pow(2)/120.0,theta.sin()/theta);
  auto b=at::where(small,0.5-s/24.0+s.pow(2)/720.0,(1.0-theta.cos())/safe);
  auto x=w.select(-1,0), y=w.select(-1,1), z=w.select(-1,2), zero=at::zeros_like(x);
  auto dims=w.sizes().vec();dims.pop_back();dims.push_back(3);dims.push_back(3);
  auto k=at::stack({zero,-z,y,z,zero,-x,-y,x,zero},-1).reshape(dims);
  return at::eye(3,w.options()).expand_as(k)+a.unsqueeze(-1).unsqueeze(-1)*k+
      b.unsqueeze(-1).unsqueeze(-1)*at::matmul(k,k);
}
}
Eigen::Matrix3d hand_initializer_float_palm(const HandProductionGeometry& g,
 const DexterousHandModel& model) {
 umr::initialize_aten_runtime();
 // Geometry is derived by the original double rest FK before RobotHand casts
 // its registered keypoint buffer to float32; do not run a float32 rest FK.
 std::unordered_map<std::string,Eigen::Matrix4d> rest;
 rest.emplace(model.robot().root_link(),Eigen::Matrix4d::Identity());
 auto mul=[](const Eigen::Matrix4d&a,const Eigen::Matrix4d&b){Eigen::Matrix4d c;
  for(int i=0;i<4;++i)for(int j=0;j<4;++j){double v=0;
   for(int k=0;k<4;++k)v+=a(i,k)*b(k,j);c(i,j)=v;}return c;};
 for(const auto& j:model.robot().joints())rest.emplace(j.child,mul(rest.at(j.parent),mul(j.origin,Eigen::Matrix4d::Identity())));
 auto points=at::empty({4,3},at::kFloat);
 for(int i=0;i<4;++i)for(int j=0;j<3;++j)points.data_ptr<float>()[3*i+j]=float(rest.at(g.spec.palm_keypoints[i])(j,3));
 auto f=points[2]-points[0];f=f/at::norm(f,2,{-1},true);
 auto a=points[3]-points[1];a=a-(a*f).sum(-1,true)*f;a=a/at::norm(a,2,{-1},true);
 auto W=at::stack({f,a,at::linalg_cross(f,a,-1)},-1).to(at::kDouble).contiguous();
 Eigen::Matrix3d out;for(int i=0;i<3;++i)for(int j=0;j<3;++j)out(i,j)=W.data_ptr<double>()[3*i+j];return out;
}
Eigen::MatrixXd hand_initializer_float_apex(const HandProductionGeometry& g,
 const DexterousHandModel& model,const Eigen::MatrixXd& angles) {
 umr::initialize_aten_runtime();
 const auto& robot=model.robot();
 if(angles.cols()!=robot.nv()-6||!angles.allFinite())throw std::invalid_argument("initializer theta shape/values");
 const int64_t B=angles.rows();const auto opts=at::TensorOptions().dtype(at::kFloat);
 if(!B)return Eigen::MatrixXd(0,15);
 auto theta=at::empty({B,angles.cols()},opts);
 for(int64_t i=0;i<B;++i)for(int j=0;j<angles.cols();++j)theta.data_ptr<float>()[i*angles.cols()+j]=float(angles(i,j));
  // Reconstruct the original breadth-first layout (including fixed joints).
  std::vector<const RobotJoint*> joints;
  std::vector<std::string> frontier{robot.root_link()}, names=frontier;
  while(!frontier.empty()) {
    std::vector<std::string> next;
    for(const auto& parent:frontier)for(const auto& joint:robot.joints())if(joint.parent==parent){
      joints.push_back(&joint);next.push_back(joint.child);names.push_back(joint.child);
    }
    frontier=std::move(next);
    if(joints.size()>robot.joints().size())throw std::runtime_error("hand float FK: cyclic tree");
  }
  if(joints.size()!=robot.joints().size())throw std::runtime_error("hand float FK: disconnected tree");
  const int64_t J=joints.size();
  std::unordered_map<std::string,int64_t> index;
  for(size_t i=0;i<names.size();++i)index.emplace(names[i],i);
  auto origin=at::empty({J,4,4},opts),axis=at::empty({J,3},opts);
  auto src=at::empty({J},at::kLong),mult=at::empty({J},opts),offset=at::empty({J},opts);
  auto rev=at::zeros({J},opts),pri=at::zeros({J},opts);
  for(int64_t j=0;j<J;++j){const auto& v=*joints[j];
    for(int a=0;a<4;++a)for(int b=0;b<4;++b)origin.data_ptr<float>()[16*j+4*a+b]=static_cast<float>(v.origin(a,b));
    for(int a=0;a<3;++a)axis.data_ptr<float>()[3*j+a]=static_cast<float>(v.axis[a]);
    const bool fixed=v.type==RobotJoint::Fixed;
    src.data_ptr<int64_t>()[j]=fixed?0:v.actuator;
    mult.data_ptr<float>()[j]=fixed?0:static_cast<float>(v.multiplier);
    offset.data_ptr<float>()[j]=fixed?0:static_cast<float>(v.offset);
    rev.data_ptr<float>()[j]=v.type==RobotJoint::Revolute;
    pri.data_ptr<float>()[j]=v.type==RobotJoint::Prismatic;
  }
  auto qj=theta.index_select(1,src)*mult+offset;
  auto motion=at::zeros({B,J,4,4},opts);
  motion.index_put_({Slice(),Slice(),Slice(0,3),Slice(0,3)},rotation(axis*(qj*rev).unsqueeze(-1)));
  motion.index_put_({Slice(),Slice(),Slice(0,3),3},axis*(qj*pri).unsqueeze(-1));
  motion.index_put_({Slice(),Slice(),3,3},1.0);
  auto local=at::matmul(origin,motion);
  std::vector<at::Tensor> poses{at::eye(4,opts).expand({B,4,4})};
  for(int64_t j=0;j<J;++j)poses.push_back(at::matmul(poses.at(index.at(joints[j]->parent)),local.select(1,j)));

 auto tip_index=at::empty({5},at::kLong),apex=at::empty({5,1,3},opts);
 for(int f=0;f<5;++f){auto& tip=g.solver.tips[f];tip_index.data_ptr<int64_t>()[f]=index.at(g.solver.link_names[tip.link]);
  for(int j=0;j<3;++j)apex.data_ptr<float>()[3*f+j]=float(tip.apex[j]);}
 auto P=at::stack(poses,1).index_select(1,tip_index);
 auto result=(at::einsum("bkij,kmj->bkmi",{P.index({Slice(),Slice(),Slice(0,3),Slice(0,3)}),apex})+P.index({Slice(),Slice(),at::indexing::None,Slice(0,3),3})).to(at::kDouble).contiguous();
 Eigen::MatrixXd out(B,15);for(int64_t i=0;i<B;++i)for(int j=0;j<15;++j)out(i,j)=result.data_ptr<double>()[15*i+j];return out;
}
}

#ifdef HTMR_INITIALIZER_SVML
#include <immintrin.h>
extern "C" __m512d htmr_hand_initializer_atan28_ha(__m512d,__m512d);
namespace {
__attribute__((target("avx512f"))) double initializer_atan2_svml(double y,double x){
 alignas(64) double a[8]{},b[8]{};a[0]=y;b[0]=x;
 _mm512_store_pd(a,htmr_hand_initializer_atan28_ha(_mm512_load_pd(a),_mm512_load_pd(b)));return a[0];
}
}
#endif
#ifdef HTMR_INITIALIZER_NUMPY
extern "C" double scipy_cblas_ddot64_(int64_t,const double*,int64_t,const double*,int64_t);
#endif
namespace htmr::emr {
double hand_initializer_atan2(double y,double x){
#ifdef HTMR_INITIALIZER_SVML
 if(__builtin_cpu_supports("avx512f")&&__builtin_cpu_supports("avx512dq")&&__builtin_cpu_supports("avx512bw")&&__builtin_cpu_supports("avx512vl"))return initializer_atan2_svml(y,x);
#endif
 return std::atan2(y,x);
}
Eigen::MatrixXd hand_initializer_axis_angles(const std::vector<Eigen::Matrix3d>& rotations){
 umr::initialize_aten_runtime();
 const int64_t T=rotations.size();if(!T)return Eigen::MatrixXd(0,3);
 auto R=at::empty({T,9},at::kDouble);
 for(int64_t t=0;t<T;++t)for(int i=0;i<3;++i)for(int j=0;j<3;++j)R.data_ptr<double>()[9*t+3*i+j]=rotations[t](i,j);
 auto m00=R.select(1,0),m01=R.select(1,1),m02=R.select(1,2),m10=R.select(1,3),m11=R.select(1,4),m12=R.select(1,5),m20=R.select(1,6),m21=R.select(1,7),m22=R.select(1,8);
 auto v=at::stack({1.+m00+m11+m22,1.+m00-m11-m22,1.-m00+m11-m22,1.-m00-m11+m22},-1);
 auto positive=v>0;
 auto a=at::where(positive,at::where(positive,v,at::ones_like(v)).sqrt(),at::zeros_like(v));
 auto a0=a.select(1,0),a1=a.select(1,1),a2=a.select(1,2),a3=a.select(1,3);
 auto candidates=at::stack({at::stack({a0.pow(2),m21-m12,m02-m20,m10-m01},-1),at::stack({m21-m12,a1.pow(2),m10+m01,m02+m20},-1),at::stack({m02-m20,m10+m01,a2.pow(2),m12+m21},-1),at::stack({m10-m01,m20+m02,m21+m12,a3.pow(2)},-1)},-2)/(2.*a.unsqueeze(-1).clamp_min(.1));
 auto best=a.argmax(-1);
 auto q=candidates.gather(-2,best.view({T,1,1}).expand({T,1,4})).squeeze(-2);
 q=q/at::norm(q,2,{-1},true);q=q/at::norm(q,2,{-1},true);
 q=at::where(q.slice(1,0,1)<0,-q,q);
 auto w=q.select(1,0),xyz=q.slice(1,1),ss=(xyz*xyz).sum(-1),small=ss<1e-6;
 auto n=at::where(small,at::ones_like(ss),ss).sqrt(),safe=w.clamp_min(.5);
 auto scale=at::where(small,(2./safe)*(1.-ss/(3.*safe.pow(2))),2.*at::atan2(n,w)/n);
 auto result=(xyz*scale.unsqueeze(-1)).contiguous();
 auto dot=[](const Eigen::Vector3d& x,const Eigen::Vector3d& y){
#ifdef HTMR_INITIALIZER_NUMPY
  return scipy_cblas_ddot64_(3,x.data(),1,y.data(),1);
#else
  return x.dot(y);
#endif
 };
 Eigen::MatrixXd out(T,3);Eigen::Vector3d previous;
 for(int64_t t=0;t<T;++t){Eigen::Vector3d x;for(int j=0;j<3;++j)x[j]=result.data_ptr<double>()[3*t+j];
  if(t){double theta=std::sqrt(dot(x,x));if(theta>1e-9){Eigen::Vector3d u=x/theta;
   double k=std::nearbyint((dot(u,previous)-theta)/(2.*std::numbers::pi));x=u*(theta+2.*std::numbers::pi*k);
  }else{double r=std::sqrt(dot(previous,previous)),k=std::nearbyint(r/(2.*std::numbers::pi));if(k!=0)x=(2.*std::numbers::pi*k/r)*previous;}}
  out.row(t)=x;previous=x;
 }
 return out;
}
}
