#include "constraints.hpp"
#include "numpy_gaussian.hpp"
#include "numpy_math.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <stdexcept>

#if HTMR_HOI_ILP64
using LapackInt = std::int64_t;
#else
using LapackInt = int;
#endif
extern "C" void HTMR_HOI_GESDD(const char*, const LapackInt*, const LapackInt*, double*, const LapackInt*, double*, double*,
                        const LapackInt*, double*, const LapackInt*, double*, const LapackInt*, LapackInt*, LapackInt*);
namespace htmr::emr::hoi {
namespace {
void require(bool ok, const char* message) { if (!ok) throw std::invalid_argument(message); }
void normal(const NormalBlock& b) {
  require(b.H.rows()==b.H.cols() && b.H.rows()==b.g.size(), "HOI normal block shape");
  require(b.H.allFinite() && b.g.allFinite(), "HOI nonfinite normal block");
}
void columns(std::span<const int> c, int n) {
  std::set<int> used;
  for(int j:c) require(j>=0 && j<n && used.insert(j).second,"HOI invalid/duplicate active column");
}
std::map<std::string,int> column_map(std::span<const std::string> names, std::span<const int> active, int floating) {
  require(active.size()>=6 && floating>=0,"HOI floating active prefix");
  std::map<std::string,int> out;
  for(size_t k=6;k<active.size();++k) {
    int i=active[k]-floating;
    require(i>=0 && i<static_cast<int>(names.size()),"HOI active joint index");
    require(out.emplace(names[i],static_cast<int>(k)).second,"HOI duplicate active joint");
  }
  return out;
}
int lookup(const std::map<std::string,int>& m, const std::string& name) {
  auto p=m.find(name); require(p!=m.end(),"HOI required joint absent from active set"); return p->second;
}
}
Vec3 unit(const Vec3& v) { return v/std::max(htmr::emr::detail::scipy_norm3(v(0),v(1),v(2)),1e-12); }
ArmColumns arm_columns(std::span<const std::string> names, std::span<const int> active, int floating) {
  const auto map=column_map(names,active,floating);
  const std::array<std::string,7> joints{"shoulder_pitch","shoulder_roll","shoulder_yaw","elbow","wrist_roll","wrist_pitch","wrist_yaw"};
  ArmColumns out;
  for(int s=0;s<2;++s) for(int j=0;j<7;++j) out[s][j]=lookup(map,std::string(s==0?"left_":"right_")+joints[j]+"_joint");
  return out;
}
std::array<int,2> knee_columns(std::span<const std::string> names, std::span<const int> active, int floating) {
  auto map=column_map(names,active,floating); return {lookup(map,"left_knee_joint"),lookup(map,"right_knee_joint")};
}
Eigen::Matrix<double,7,1> palm_null_vector(const Matrix& input) {
  require(input.rows()==6 && input.cols()==7 && input.allFinite(),"HOI palm block must be finite 6 x 7");
  // NumPy linalg.svd uses gesdd(full_matrices=True). The exact pinned backend
  // matters at rank deficiency; preserve its last vector, not a larger null projector.
  Matrix a=input, u(6,6), vt(7,7); Vector singular(6);
  const char job='A'; const LapackInt m=6,n=7,lda=6,ldu=6,ldvt=7;
  LapackInt info=0,lwork=-1; double query=0; std::array<LapackInt,48> iwork{};
  HTMR_HOI_GESDD(&job,&m,&n,a.data(),&lda,singular.data(),u.data(),&ldu,vt.data(),&ldvt,&query,&lwork,iwork.data(),&info);
  if(info!=0 || !std::isfinite(query) || query<1 || query>std::numeric_limits<int>::max()) throw std::runtime_error("HOI SVD workspace query failed");
  lwork=static_cast<LapackInt>(query); std::vector<double> work(lwork); a=input;
  HTMR_HOI_GESDD(&job,&m,&n,a.data(),&lda,singular.data(),u.data(),&ldu,vt.data(),&ldvt,work.data(),&lwork,iwork.data(),&info);
  if(info!=0) throw std::runtime_error("HOI palm SVD failed");
  return vt.row(6).transpose();
}
Vec3 elbow_residual(const Vec3& s,const Vec3& e,const Vec3& target) { const Vec3 v=e-s; return v-htmr::emr::detail::scipy_norm3(v(0),v(1),v(2))*target; }
Vec3 target_direction(const Vec3& human,const Mat3& rh,const Mat3& rr) {
  Vec3 local,out;
  for(int i=0;i<3;++i)local(i)=(rh(0,i)*human(0)+rh(1,i)*human(1))+rh(2,i)*human(2);
  for(int i=0;i<3;++i)out(i)=htmr::emr::detail::numpy_einsum3(rr(i,0),rr(i,1),rr(i,2),local(0),local(1),local(2));
  return out;
}
Eigen::Vector2d elbow_weights(const ElbowSchedule& cfg,const Eigen::Vector2d& blend,double soft) {
  require(std::isfinite(cfg.weight_cm) && std::isfinite(cfg.free_scale) && std::isfinite(cfg.bind_scale) && blend.allFinite() && std::isfinite(soft),"HOI nonfinite elbow weight");
  Eigen::Vector2d out;
  for(int k=0;k<2;++k) out(k)=100*cfg.weight_cm*(1-(1-cfg.free_scale)*(1-std::clamp(blend(1-k),0.,1.)))*(1-(1-cfg.bind_scale)*soft);
  return out;
}
Eigen::Vector2d add_elbow_rows(NormalBlock& b,const ElbowFrame& f,const ArmColumns& cols,
    const std::array<Vec3,2>& targets,const Eigen::Vector2d& weights) {
  normal(b); require(weights.allFinite(),"HOI nonfinite elbow weight");
  // Validate the full request before modifying either side's normal block.
  for(int s=0;s<2;++s) {
    columns(cols[s],b.g.size()); const auto& a=f.arms[s]; const auto& p=f.palm_jacobians[1-s];
    require(a.shoulder.allFinite() && a.elbow.allFinite() && targets[s].allFinite(),"HOI nonfinite elbow geometry");
    for(const Matrix* j:{&a.shoulder_jacobian,&a.elbow_jacobian}) require(j->rows()==3 && j->cols()==b.g.size() && j->allFinite(),"HOI elbow Jacobian shape/values");
    require(p.rows()==6 && p.cols()==b.g.size() && p.allFinite(),"HOI palm Jacobian shape/values");
  }
  Eigen::Vector2d stats;
  for(int s=0;s<2;++s) {
    const auto& a=f.arms[s]; Matrix palm(6,7), jr_arm(3,7);
    const Mat3 projection=Mat3::Identity()-targets[s]*unit(a.elbow-a.shoulder).transpose();
    const Matrix difference=a.elbow_jacobian-a.shoulder_jacobian;
    Matrix jr(3,difference.cols());
    for(int i=0;i<3;++i)for(int j=0;j<jr.cols();++j)jr(i,j)=(projection(i,0)*difference(0,j)+projection(i,1)*difference(1,j))+projection(i,2)*difference(2,j);
    for(int j=0;j<7;++j) { palm.col(j)=f.palm_jacobians[1-s].col(cols[s][j]); jr_arm.col(j)=jr.col(cols[s][j]); }
    const auto n=palm_null_vector(palm); Vec3 velocity=Vec3::Zero();
    for(int i=0;i<3;++i)for(int j=0;j<7;++j)velocity(i)+=jr_arm(i,j)*n(j);
    const Vec3 residual=elbow_residual(a.shoulder,a.elbow,targets[s]);
    const double w2=weights(s)*weights(s);
    const double aa=htmr::emr::detail::numpy_einsum3(velocity(0),velocity(1),velocity(2),velocity(0),velocity(1),velocity(2));
    const double ar=htmr::emr::detail::numpy_einsum3(velocity(0),velocity(1),velocity(2),residual(0),residual(1),residual(2));
    for(int i=0;i<7;++i) {
      b.g(cols[s][i])-=w2*ar*n(i);
      for(int j=0;j<7;++j) b.H(cols[s][i],cols[s][j])+=(w2*aa)*(n(i)*n(j));
    }
    stats(s)=htmr::emr::detail::scipy_norm3(residual(0),residual(1),residual(2));
  }
  return stats;
}
Eigen::Vector2d add_scheduled_elbow_rows(NormalBlock& b,const ElbowFrame& f,const ArmColumns& cols,
    const std::array<Vec3,2>& world_targets,const Eigen::Vector2d& blend,const ElbowSchedule& cfg,
    int iteration,int total,double soft) {
  if(cfg.weight_cm<=0 || iteration<cfg.start_iter) return Eigen::Vector2d::Zero();
  auto targets=world_targets;
  if(iteration>=total-cfg.hold_iters) for(int s=0;s<2;++s) targets[s]=unit(f.arms[s].elbow-f.arms[s].shoulder);
  return add_elbow_rows(b,f,cols,targets,elbow_weights(cfg,blend,soft));
}
double sagittal_flexion(const Vec3& hip,const Vec3& knee,const Vec3& ankle,const Vec3& lateral) {
  require(hip.allFinite() && knee.allFinite() && ankle.allFinite() && lateral.allFinite(),"HOI nonfinite leg geometry");
  const Vec3 u=unit(lateral); Vec3 v1=knee-hip,v2=ankle-knee;
  const auto dot=[](const Vec3&a,const Vec3&b){return (a(0)*b(0)+a(1)*b(1))+a(2)*b(2);};
  v1-=dot(v1,u)*u; v2-=dot(v2,u)*u;
  return numpy_acos(std::clamp(dot(v1,v2)/std::max(std::sqrt(dot(v1,v1))*std::sqrt(dot(v2,v2)),1e-12),-1.,1.));
}
Matrix human_knee_flexion(std::span<const KneeFrame> frames,double sigma,const Eigen::Vector2d& qmin,const Eigen::Vector2d& qmax,double margin) {
  require(std::isfinite(sigma) && std::isfinite(margin) && !qmin.hasNaN() && !qmax.hasNaN(),"HOI invalid knee filtering/clipping");
  Matrix out(frames.size(),2);
  for(size_t t=0;t<frames.size();++t) for(int s=0;s<2;++s) {
    const auto& f=frames[t]; Vec3 lat=f.hip_lateral[s];
    if(!lat.allFinite() || lat.norm()<.5) lat=f.hip[0]-f.hip[1];
    out(t,s)=sagittal_flexion(f.hip[s],f.knee[s],f.ankle[s],lat);
  }
  if(sigma>0 && !frames.empty())out=numpy_gaussian_filter(out,sigma);
  for(int t=0;t<out.rows();++t)for(int s=0;s<2;++s)out(t,s)=std::min(std::max(out(t,s),qmin(s)+margin),qmax(s));
  return out;
}
void add_knee_rows(NormalBlock& b,const Vector& y,const std::array<int,2>& cols,const Eigen::Vector2d& theta,double weight) {
  if(weight<=0)return;
  normal(b); columns(cols,b.g.size()); require(y.size()==b.g.size() && y.allFinite() && theta.allFinite() && std::isfinite(weight),"HOI invalid knee rows");
  const double w=weight*180/std::numbers::pi, w2=w*w;
  for(int j=0;j<2;++j){const int k=cols[j]; b.H(k,k)+=w2;b.g(k)-=w2*(y(k)-theta(j));}
}
void add_hip_centre_rows(NormalBlock& b,const Eigen::Vector2d& p,const Matrix& j,const Eigen::Vector2d& target,double weight) {
  if(weight<=0)return;
  normal(b);require(j.rows()==2 && j.cols()==b.g.size() && j.allFinite() && p.allFinite() && target.allFinite() && std::isfinite(weight),"HOI invalid hip rows");
  const double w2=weight*weight;const Eigen::Vector2d d=p-target;
  for(int i=0;i<j.cols();++i){
    b.g(i)-=w2*(j(0,i)*d(0)+j(1,i)*d(1));
    for(int k=0;k<j.cols();++k)b.H(i,k)+=w2*(j(0,i)*j(0,k)+j(1,i)*j(1,k));
  }
}
HipCentre hip_centre(const RobotKinematics& robot,const RobotPose& pose,std::span<const std::string> links,std::span<const int> active) {
  require(!links.empty(),"HOI empty hip link set"); columns(active,robot.nv());
  HipCentre out{Eigen::Vector2d::Zero(),Matrix::Zero(2,active.size())};
  for(const auto& link:links){ out.position+=robot.frame(pose,link).block<2,1>(0,3);const Matrix j=robot.jacobian(pose,link);for(size_t c=0;c<active.size();++c)out.jacobian.col(c)+=j.col(active[c]).head<2>();}
  out.position/=links.size();out.jacobian/=links.size();return out;
}
}
