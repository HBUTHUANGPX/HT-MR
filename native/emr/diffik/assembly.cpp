#include "emr/profiling.hpp"
#include "assembly.hpp"
#ifdef HTMR_EMR_FAST_BACKEND
#include "emr/solver/fast_backend.hpp"
#endif
#ifdef HTMR_EMR_XLA_AVX_GEMM
#include "xla_gram.hpp"
#include "xla_small_dot.hpp"
#endif
#include <stdexcept>
#include <cmath>
#include <vector>
#include <limits>
namespace htmr::emr {
Linearization assemble_fast(const TaskRows&t,const Eigen::VectorXd&reg,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b){
 if(!fast_solver_available())throw std::runtime_error("FAST requires an enabled AVX2/FMA backend and compatible CPU");
#ifdef HTMR_EMR_FAST_BACKEND
 const auto n=t.J.cols(),r=t.J.rows();
 if(n>std::numeric_limits<int>::max()||r>std::numeric_limits<int>::max()||t.desired.size()!=r||t.weight.size()!=r||reg.size()!=n||G.cols()!=n||G.rows()!=h.size()||h.size()!=penalty.size()||A.cols()!=n||A.rows()!=b.size())throw std::invalid_argument("FAST diff IK row dimensions");
 thread_local Eigen::MatrixXd weighted;
 thread_local Eigen::VectorXd desired;
 weighted=t.weight.asDiagonal()*t.J;desired=t.weight.cwiseProduct(t.desired);
 Qp q;q.P.resize(n,n);q.c.resize(n);double error=0.;
 fast_backend::assemble(static_cast<int>(r),static_cast<int>(n),weighted.data(),desired.data(),reg.data(),damping,q.P.data(),q.c.data(),&error);
 q.G=G;q.h=h;q.penalty=penalty;q.A=A;q.b=b;
 return {std::move(q),error+(-h).cwiseMax(0.).dot(penalty)+1e6*b.cwiseAbs().sum()};
#else
 throw std::runtime_error("FAST backend was not compiled");
#endif
}
namespace {
#ifdef HTMR_EMR_XLA_AVX_GEMM
struct AlignedBuffer {
 std::vector<double,Eigen::aligned_allocator<double>> storage;
 double* data(Eigen::Index size){
  if(storage.size()<static_cast<std::size_t>(size))storage.resize(size);
  return storage.data();
 }
};
struct AssemblyScratch { AlignedBuffer weighted,desired,transposed,gram; };

double whole_offline_violation372(const Eigen::VectorXd& h,
                                 const Eigen::VectorXd& penalty) {
 // Frozen bitcast_dot_fusion.8/.1: four four-lane FMA accumulators,
 // followed by a four-row epilogue. This is not a generic dot policy.
 double acc[16]; for (auto& v : acc) v = -0.; acc[0] = 0.;
 for (int i = 0; i < 368; i += 16)
  for (int k = 0; k < 16; ++k)
   acc[k] = std::fma(std::max(-h[i+k],0.),penalty[i+k],acc[k]);
 double lane[4];
 for (int k = 0; k < 4; ++k) {
  lane[k] = acc[k];
  for (int group = 1; group < 4; ++group) lane[k] = acc[4*group+k] + lane[k];
 }
 const double sum = (lane[3]+lane[1]) + (lane[2]+lane[0]);
 double tail[4] = {sum,-0.,-0.,-0.};
 for (int k = 0; k < 4; ++k)
  tail[k] = std::fma(std::max(-h[368+k],0.),penalty[368+k],tail[k]);
 return (tail[3]+tail[1]) + (tail[2]+tail[0]);
}
#endif
}
Linearization assemble(const TaskRows&t,const Eigen::VectorXd&reg,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b){
 return assemble(t,reg,damping,G,h,penalty,A,b,ViolationCostContext::Standalone);
}
Linearization assemble(const TaskRows&t,const Eigen::VectorXd&reg,double damping,const Eigen::MatrixXd&G,const Eigen::VectorXd&h,const Eigen::VectorXd&penalty,const Eigen::MatrixXd&A,const Eigen::VectorXd&b,ViolationCostContext context){
 HTMR_PROFILE_SCOPE("assemble");
 if(context!=ViolationCostContext::Standalone&&context!=ViolationCostContext::WholeOffline372)
  throw std::invalid_argument("unknown violation cost context");
 if(context==ViolationCostContext::WholeOffline372){
#ifndef HTMR_EMR_XLA_AVX_GEMM
  throw std::invalid_argument("whole-Offline violation context requires the pinned XLA profile");
#endif
  if(h.size()!=372)throw std::invalid_argument("whole-Offline violation context requires 372 constraints");
 }
 const auto n=t.J.cols(),r=t.J.rows();
 if(t.desired.size()!=r||t.weight.size()!=r||reg.size()!=n||G.cols()!=n||G.rows()!=h.size()||h.size()!=penalty.size()||A.cols()!=n||A.rows()!=b.size())throw std::invalid_argument("diff IK row dimensions");
#ifdef HTMR_EMR_XLA_AVX_GEMM
 // Per-thread high-water buffers survive shape changes. Materialize the
 // same products in the same layouts; no output aliases this scratch.
 thread_local AssemblyScratch scratch;
 Eigen::Map<Eigen::MatrixXd,Eigen::Aligned16> WJ(scratch.weighted.data(r*n),r,n);
 Eigen::Map<Eigen::VectorXd,Eigen::Aligned16> wv(scratch.desired.data(r),r);
 WJ=t.weight.asDiagonal()*t.J;wv=t.weight.cwiseProduct(t.desired);
#else
 Eigen::MatrixXd WJ=t.weight.asDiagonal()*t.J;Eigen::VectorXd wv=t.weight.cwiseProduct(t.desired);
#endif
 double error=wv.squaredNorm();Qp q;
#ifdef HTMR_EMR_XLA_AVX_GEMM
 // XLA TreeReductionRewriter splits long reductions into SAME-padded
 // 32-element windows. Squaring is materialized before this reduction.
 if(r<=32){
  error=r?wv[0]*wv[0]:0.;
  if(r>1)error=std::fma(wv[0],wv[0],wv[1]*wv[1]);
  for(Eigen::Index i=2;i<r;++i)error=std::fma(wv[i],wv[i],error);
 }else{
  const Eigen::Index blocks=(r+31)/32,pad=(blocks*32-r)/2;
  error=0.;for(Eigen::Index block=0;block<blocks;++block){double partial=0.;
   for(Eigen::Index k=block*32-pad;k<(block+1)*32-pad;++k)partial+=k>=0&&k<r?wv[k]*wv[k]:0.;
   error+=partial;
  }
 }
#endif
#ifdef HTMR_EMR_XLA_AVX_GEMM
 // Pinned XLA single-thread CPU dispatch: small/tiled and vector dots have
 // separate compiled kernels. This branch is only its Eigen runtime region.
 if(n>3&&r>3&&(r>128||n>32)){
  if(!__builtin_cpu_supports("avx"))throw std::runtime_error("the configured XLA Gram profile requires AVX");
  using RowMajorMatrix=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
  Eigen::Map<RowMajorMatrix,Eigen::Aligned16> packed(scratch.transposed.data(r*n),r,n);
  Eigen::Map<RowMajorMatrix,Eigen::Aligned16> gram(scratch.gram.data(n*n),n,n);
  packed=WJ;
  detail::xla_avx_gram(packed.data(),gram.data(),r,n);q.P=gram;
 }else if(n>1){
  // TiledSmallGemmEmitter and EmitNaiveLlvmIrGemm both accumulate in
  // contraction order. LLVM contracts the naive multiply/add to FMA.
  // A single output column instead uses the fused vector-dot emitter.
  q.P=Eigen::MatrixXd::Zero(n,n);
  for(Eigen::Index i=0;i<n;++i)for(Eigen::Index j=0;j<n;++j)
   for(Eigen::Index k=0;k<r;++k)q.P(i,j)=std::fma(WJ(k,i),WJ(k,j),q.P(i,j));
 }else if(n==1){
  q.P.resize(1,1);
  auto v=[&](Eigen::Index i){return WJ(i,0);};
  q.P(0,0)=detail::xla_elemental_dot(r,1,v,v,true);
 }else
#endif
 q.P=WJ.transpose()*WJ;
#ifdef HTMR_EMR_XLA_AVX_GEMM
 if(n==1){
  // Scalar final-add fusion contracts damping*error into regularization.
  const double diagonal=std::fma(damping,error,reg[0]);
  q.P(0,0)=r==1?std::fma(WJ(0,0),WJ(0,0),diagonal):q.P(0,0)+diagonal;
 }else if(r==1){
  // The rank-one HLO dot becomes an elementwise multiply inside the final
  // select/add fusion. LLVM contracts that product into the diagonal add.
  for(Eigen::Index j=0;j<n;++j)q.P(j,j)=std::fma(WJ(0,j),WJ(0,j),reg[j]+damping*error);
 }else q.P.diagonal().array()+=reg.array()+damping*error;
#else
 q.P.diagonal()+=reg.array().matrix();q.P.diagonal().array()+=damping*error;
#endif
#ifdef HTMR_EMR_XLA_AVX_GEMM
 // XLA lowers this vector-by-row-major matrix dot to column-major GEMV:
 // negate the vector first, then accumulate contraction indices in order.
 q.c=Eigen::VectorXd::Zero(n);
 for(Eigen::Index j=0;j<n;++j){
  q.c[j]=detail::xla_elemental_dot(r,n,[&](Eigen::Index i){return -wv[i];},[&](Eigen::Index i){return WJ(i,j);});
 }
#else
 q.c=-(wv.transpose()*WJ).transpose();
#endif
 q.G=G;q.h=h;q.penalty=penalty;q.A=A;q.b=b;
 double violation=(-h).cwiseMax(0.).dot(penalty);
#ifdef HTMR_EMR_XLA_AVX_GEMM
 if(context==ViolationCostContext::WholeOffline372)violation=whole_offline_violation372(h,penalty);
 else {violation=0.;for(Eigen::Index i=0;i<h.size();++i)violation=std::fma(std::max(-h[i],0.),penalty[i],violation);}
#endif
 return {std::move(q),error+violation+1e6*b.cwiseAbs().sum()};
}
}
