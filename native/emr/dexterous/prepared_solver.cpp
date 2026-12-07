#include "prepared_solver.hpp"
#include "bounds.hpp"
#ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
#include "emr/diffik/xla_gram.hpp"
#include "emr/diffik/step.hpp"
#include "emr/diffik/xla_small_dot.hpp"
#endif
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>
namespace htmr::emr {
namespace {
using Vec=Eigen::VectorXd;
using Mat=Eigen::MatrixXd;
void require(bool ok,const char* what){if(!ok)throw std::invalid_argument(what);}
void bounds_shape(const DexterousPreparedBounds& b,int nv){
  require(nv>=6&&b.lower.size()==nv&&b.upper.size()==nv,"prepared solver: bounds dimensions");
  require(b.lower.allFinite()&&b.upper.allFinite()&&(b.lower.array()<=b.upper.array()).all(),"prepared solver: invalid bounds");
}
void options_valid(const DexterousPreparedOptions& o){
  require(std::isfinite(o.cost_scale)&&o.cost_scale>0&&std::isfinite(o.regularization)&&o.regularization>=0&&
          std::isfinite(o.damping)&&o.damping>=0&&std::isfinite(o.penalty)&&o.penalty>=0&&
          std::isfinite(o.penalty_true)&&o.penalty_true>=0&&std::isfinite(o.margin_mm),"prepared solver: invalid cost/penalty options");
  require(o.trust_translation>0&&std::isfinite(o.trust_translation)&&o.trust_rotation>0&&std::isfinite(o.trust_rotation)&&
          o.trust_joint>0&&std::isfinite(o.trust_joint)&&o.radius>0&&std::isfinite(o.radius)&&
          o.shrink>0&&o.shrink<1&&o.minimum_radius>0&&std::isfinite(o.minimum_radius)&&
          o.tolerance>=0&&std::isfinite(o.tolerance)&&std::isfinite(o.stop_relative),"prepared solver: invalid trust options");
}
// XLA TreeReductionRewriter uses SAME-padded windows of 32, recursively.
// Materialize squared lanes before reducing long vectors; an Eigen reduction
// groups different lanes and changes merit even when every input is exact.
double source_sum(Vec values){
  while(values.size()>32){
    const Eigen::Index blocks=(values.size()+31)/32,pad=(blocks*32-values.size())/2;
    Vec next(blocks);
    for(Eigen::Index b=0;b<blocks;++b){double v=0.;
      for(Eigen::Index k=b*32-pad;k<(b+1)*32-pad;++k)v+=k>=0&&k<values.size()?values[k]:0.;
      next[b]=v;
    }
    values=std::move(next);
  }
  double v=0.;for(Eigen::Index k=0;k<values.size();++k)v+=values[k];return v;
}
double source_square_sum(const Vec& values){
  if(values.size()>32)return source_sum(values.array().square().matrix());
  if(values.size()==0)return 0.;
  double v=values[0]*values[0];
  if(values.size()>1)v=std::fma(values[0],values[0],values[1]*values[1]);
  for(Eigen::Index k=2;k<values.size();++k)v=std::fma(values[k],values[k],v);
  return v;
}
bool same_x(const Vec& a,const Vec& b){return a.size()==b.size()&&std::memcmp(a.data(),b.data(),sizeof(double)*a.size())==0;}
void row_shape(const DexterousCostRows& r,int nv){
  require(r.main_jacobian.rows()==r.main.size()&&r.main_jacobian.cols()==nv&&
          r.object_jacobian.rows()==r.object.size()&&r.object_jacobian.cols()==nv&&
          r.hard_jacobian.rows()==r.hard.size()&&r.hard_jacobian.cols()==nv,"prepared solver: Jacobian dimensions");
}
}
DexterousPreparedBounds dexterous_prepared_bounds(const Vec& lower,const Vec& upper,const Vec& previous,
    bool has_previous,double translation_cap,double joint_cap,double steps,std::optional<double> override_cap){
  const auto box=feasible_box(lower,upper,previous,has_previous,translation_cap,joint_cap,steps,override_cap);
  DexterousPreparedBounds b{box.first,box.second};bounds_shape(b,static_cast<int>(previous.size()));return b;
}
DexterousEvaluation dexterous_prepared_merit(const DexterousPreparedState& p,const DexterousCostRows& r,
    const DexterousPreparedOptions& o){
  const int nv=static_cast<int>(p.rows.x.size())-1,n_prior=nv+3*static_cast<int>(p.rows.pads.size());
  require(nv>=6&&n_prior<=r.main.size()&&p.selected.size()==static_cast<int>(p.rows.pads.size()),"prepared solver: merit/selection dimensions");
  const int K=static_cast<int>(r.object.size());
  require(r.hard.size()>K&&r.hard.size()-K==static_cast<int>(p.rows.palm.size()),"prepared solver: merit needs selected palm rows");
  require(p.all_depths_mm.size()>0&&p.all_depths_mm.allFinite()&&(p.all_depths_mm.array()>=0).all(),"prepared solver: all-surface depths required");
  #ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
  const double prior=source_square_sum(r.main.tail(n_prior));
  Vec excess=(p.all_depths_mm.array()-o.cost.eps_mm).max(0.).matrix();
  if(p.all_depths_m.size()){
    require(p.all_depths_m.size()==p.all_depths_mm.size()&&p.all_depths_m.allFinite()&&
            (p.all_depths_m.array()>=0).all(),"prepared solver: invalid raw surface depths");
    const double scale=1000*p.rows.has_object;
    for(Eigen::Index i=0;i<excess.size();++i)
      excess[i]=std::max(std::fma(p.all_depths_m[i],scale,-o.cost.eps_mm),0.);
  }
  const double barrier=source_square_sum(excess);
  const double cost=std::fma(o.cost.w_obj*o.cost.w_obj,barrier,source_square_sum(r.main));
#else
  const double prior=r.main.tail(n_prior).squaredNorm();
  const double barrier=(p.all_depths_mm.array()-o.cost.eps_mm).max(0.).square().sum();
  const double cost=r.main.squaredNorm()+o.cost.w_obj*o.cost.w_obj*barrier;
#endif
  // Undo the QP tightening before computing the true acceptance violation.
  const double palm_gap=r.hard.tail(r.hard.size()-K).minCoeff()+o.cost.m_mm+o.margin_mm;
  const double violation=std::max(p.all_depths_mm.maxCoeff()-o.cost.delta_max_mm,0.)+
                         std::max(o.cost.m_mm-palm_gap,0.);
  #ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
  return {std::fma(o.penalty_true,violation,cost),cost,cost-prior,violation,p.selected};
#else
  return {cost+o.penalty_true*violation,cost,cost-prior,violation,p.selected};
#endif
}
DexterousLinearization dexterous_assemble_qp(const DexterousCostRows& r,const Vec& x,
    const DexterousPreparedBounds& b,double cost,const DexterousPreparedOptions& o){
  const int nv=static_cast<int>(x.size())-1;bounds_shape(b,nv);row_shape(r,nv);options_valid(o);
  require(std::isfinite(cost)&&cost>=0,"prepared solver: invalid internal cost");
  Vec residual(r.main.size()+r.object.size());residual<<r.main,r.object;
  Mat J(residual.size(),nv);J<<r.main_jacobian,r.object_jacobian;
  DexterousLinearization out;
#ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
  // Original linearize: dot_general materializes Jr.T @ Jr before the
  // scale/diagonal fusion. Eigen's ordinary Matrix product has a different
  // accumulation tree. Reuse the isolated XLA CPU Tensor contraction backend.
  Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> packed=J,gram(nv,nv);
  if(J.rows()>128||nv>32) {
    detail::xla_avx_gram(packed.data(),gram.data(),J.rows(),nv);
  } else {
    gram.setZero();
    for(int i=0;i<nv;++i)for(int j=0;j<nv;++j)
      for(int k=0;k<J.rows();++k)gram(i,j)=std::fma(J(k,i),J(k,j),gram(i,j));
  }
  out.Q=o.cost_scale*gram;
  const double diagonal=std::fma(o.damping*o.cost_scale,cost,o.regularization);
  for(int j=0;j<nv;++j)out.Q(j,j)=std::fma(o.cost_scale,gram(j,j),diagonal);
  out.c.resize(nv);
  for(int j=0;j<nv;++j)out.c[j]=o.cost_scale*detail::xla_elemental_dot(
      J.rows(),nv,[&](Eigen::Index k){return residual[k];},[&](Eigen::Index k){return J(k,j);});
#else
  out.Q=o.cost_scale*(J.transpose()*J);
  out.Q.diagonal().array()+=o.regularization+o.damping*o.cost_scale*cost;
  out.c=o.cost_scale*(J.transpose()*residual);
#endif
  out.G=-r.hard_jacobian;out.h=r.hard;
  out.upper=Vec::Constant(nv,1e3);out.lower=Vec::Constant(nv,-1e3);
  for(int i=0;i<nv;++i)if(i<3||i>=6){const int xi=i<3?i:i+1;
    out.upper[i]=b.upper[i]-x[xi];out.lower[i]=b.lower[i]-x[xi];}
  return out;
}
DexterousConvergeOptions dexterous_prepared_converge_options(int nv,int hard_rows,const DexterousPreparedOptions& o){
  require(nv>=6&&hard_rows>=0,"prepared solver: controller dimensions");options_valid(o);
  DexterousConvergeOptions c;c.radius=o.radius;c.shrink=o.shrink;c.minimum_radius=o.minimum_radius;
  c.tol=o.tolerance;c.stop_relative=o.stop_relative;c.cost_scale=o.cost_scale;c.qp=o.qp;
  c.trust_scale=Vec::Constant(nv,o.trust_joint);c.trust_scale.head<3>().setConstant(o.trust_translation);c.trust_scale.segment<3>(3).setConstant(o.trust_rotation);
  c.penalty.resize(hard_rows+2*nv);c.penalty.head(hard_rows).setConstant(o.penalty*o.cost_scale);
  c.penalty.tail(2*nv).setConstant(1e3*o.penalty*o.cost_scale);return c;
}
Vec dexterous_retract_project(const Vec& x,const Vec& v,const DexterousPreparedBounds& b){
  const int nv=static_cast<int>(x.size())-1;bounds_shape(b,nv);
  require(v.size()==nv&&x.allFinite()&&v.allFinite()&&x.segment<4>(3).squaredNorm()>0,"prepared solver: invalid retraction input");
#ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
  Vec out=integrate_quaternion_base(x,v,1.);
#else
  const Eigen::Vector3d rv=v.segment<3>(3);const double theta_sq=rv.dot(rv);
  const bool small=theta_sq<1e-8;const double theta=std::sqrt(small?1.:theta_sq);
  const double w2=small?1.-theta_sq/8.:std::cos(theta/2.);
  const double s=small?.5-theta_sq/48.:std::sin(theta/2.)/theta;
  const double x2=s*rv[0],y2=s*rv[1],z2=s*rv[2],w1=x[3],x1=x[4],y1=x[5],z1=x[6];
  Eigen::Vector4d q;q<<w1*w2-x1*x2-y1*y2-z1*z2,
      w1*x2+x1*w2+y1*z2-z1*y2,w1*y2-x1*z2+y1*w2+z1*x2,w1*z2+x1*y2-y1*x2+z1*w2;
  q/=q.norm();Vec out=x;out.segment<4>(3)=q;
#endif
  for(int i=0;i<nv;++i)if(i<3||i>=6){const int xi=i<3?i:i+1;out[xi]=std::clamp(x[xi]+v[i],b.lower[i],b.upper[i]);}
  return out;
}
DexterousPreparedSolver::DexterousPreparedSolver(DexterousPrepare f,DexterousPreparedBounds b,DexterousPreparedOptions o)
    :callback_(std::move(f)),bounds_(std::move(b)),options_(std::move(o)){
  require(static_cast<bool>(callback_),"prepared solver: missing geometry callback");
  bounds_shape(bounds_,static_cast<int>(bounds_.lower.size()));options_valid(options_);
}
const DexterousPreparedSolver::Cache& DexterousPreparedSolver::prepare(const Vec& x){
  bounds_shape(bounds_,static_cast<int>(x.size())-1);require(x.allFinite(),"prepared solver: nonfinite x");
  if(cache_&&same_x(cache_->prepared.rows.x,x))return *cache_;
  Cache next;next.prepared=callback_(x);
  require(same_x(next.prepared.rows.x,x),"prepared solver: callback returned geometry for a different x");
  #ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
  next.rows=dexterous_cost_rows(next.prepared.rows,options_.cost,options_.margin_mm,
                              ArithmeticProfile::Legacy,options_.row_context);
#else
  next.rows=dexterous_cost_rows(next.prepared.rows,options_.cost,options_.margin_mm);
#endif
  require(next.rows.main.allFinite()&&next.rows.object.allFinite()&&next.rows.hard.allFinite()&&
          next.rows.main_jacobian.allFinite()&&next.rows.object_jacobian.allFinite()&&next.rows.hard_jacobian.allFinite(),"prepared solver: nonfinite rows");
  const int nm=static_cast<int>(next.rows.main.size()),nh=static_cast<int>(next.rows.hard.size()),no=static_cast<int>(next.rows.object.size());
  require((!main_rows_||*main_rows_==nm)&&(!hard_rows_||*hard_rows_==nh)&&(!object_rows_||*object_rows_==no),"prepared solver: row shapes changed within frame");
  next.evaluation=dexterous_prepared_merit(next.prepared,next.rows,options_);
  require(std::isfinite(next.evaluation.merit),"prepared solver: nonfinite merit");
  main_rows_=nm;hard_rows_=nh;object_rows_=no;cache_=std::move(next);return *cache_;
}
DexterousEvaluation DexterousPreparedSolver::evaluate(const Vec& x,std::optional<double> bound){
  const auto& c=prepare(x);
  if(bound&&options_.lazy_merit){const double lower=
#ifdef HTMR_EMR_HAND_XLA_ASSEMBLY
    source_square_sum(c.rows.main);
#else
    c.rows.main.squaredNorm();
#endif
    if(lower>=*bound)return {lower,0.,0.,0.,Eigen::VectorXi::Zero(c.prepared.selected.size())};}
  return c.evaluation;
}
DexterousLinearization DexterousPreparedSolver::linearize(const Vec& x,const DexterousEvaluation& e){
  const auto& c=prepare(x);
  require(e.internal_cost==c.evaluation.internal_cost&&e.merit==c.evaluation.merit&&e.selected.size()==c.prepared.selected.size()&&
          (e.selected.array()==c.prepared.selected.array()).all(),"prepared solver: linearization requires this x's full evaluation");
  return dexterous_assemble_qp(c.rows,x,bounds_,e.internal_cost,options_);
}
Vec DexterousPreparedSolver::integrate_project(const Vec& x,const Vec& v)const{return dexterous_retract_project(x,v,bounds_);}
DexterousConvergeResult DexterousPreparedSolver::solve(const Vec& x,int max_iterations,const std::optional<WarmStart>& warm){
  require(max_iterations>=0,"prepared solver: negative iteration count");
  const auto& initial=prepare(x);
  const auto options=dexterous_prepared_converge_options(static_cast<int>(x.size())-1,static_cast<int>(initial.rows.hard.size()),options_);
  DexterousProgram p;
  p.evaluate=[this](const Vec& q,std::optional<double> bound){return evaluate(q,bound);};
  p.linearize=[this](const Vec& q,const DexterousEvaluation& e){return linearize(q,e);};
  p.integrate_project=[this](const Vec& q,const Vec& v){return integrate_project(q,v);};
  return dexterous_converge(p,x,max_iterations,options,warm);
}
}
