#include "surface_information.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
extern "C" void htmr_emr_scipy_dpbsv_(const char*,const int*,const int*,const int*,
    double*,const int*,double*,const int*,int*);
namespace htmr::emr::dexterous {
Eigen::MatrixXd information_smooth(const Eigen::MatrixXd &delta,
    const std::vector<Eigen::MatrixXd> &hessians, const std::vector<bool> &polished,
    const Eigen::VectorXd &prior, double lambda) {
  const Eigen::Index T=delta.rows(),n=delta.cols();
  if(T<3||lambda<=0) return delta;
  if(n<1||T>std::numeric_limits<int>::max()/n||n>(std::numeric_limits<int>::max()-1)/2)
    throw std::invalid_argument("information smoother dimensions exceed LP64");
  if(hessians.size()!=static_cast<size_t>(T)||polished.size()!=static_cast<size_t>(T)||prior.size()!=n)
    throw std::invalid_argument("information smoother input dimensions");
  if(!delta.allFinite()||!prior.allFinite()||!std::isfinite(lambda))
    throw std::invalid_argument("information smoother requires finite inputs");
  const int count=static_cast<int>(T*n),bandwidth=static_cast<int>(2*n),rows=bandwidth+1,one=1;
  Eigen::MatrixXd bands=Eigen::MatrixXd::Zero(rows,count);
  Eigen::VectorXd rhs(count),squared=prior.array().square();
  Eigen::VectorXd b0=Eigen::VectorXd::Zero(T),b1=Eigen::VectorXd::Zero(T-1);
  for(int a=0;a<3;++a)for(Eigen::Index t=0;t<T-2;++t)b0[a+t]+=a==1?4.:1.;
  for(int a=0;a<2;++a)for(Eigen::Index t=0;t<T-2;++t)b1[a+t]+=-2.;
  for(Eigen::Index t=0;t<T;++t){
    const auto &h=hessians[t];
    if(h.rows()!=n||h.cols()!=n)throw std::invalid_argument("information Hessian dimensions");
    Eigen::MatrixXd a=Eigen::MatrixXd::Zero(n,n);
    if(polished[t]) {
      if(!h.allFinite())throw std::invalid_argument("nonfinite information Hessian");
      for(Eigen::Index i=0;i<n;++i)for(Eigen::Index j=0;j<n;++j)a(i,j)=.5*(h(i,j)+h(j,i));
    } else a.diagonal()=squared;
    for(Eigen::Index i=0;i<n;++i){
      for(Eigen::Index j=i;j<n;++j)bands(bandwidth+i-j,t*n+j)=a(i,j);
      // NumPy contiguous einsum uses two lanes, reversed groups of four
      // vectors, then an ascending two-lane tail (no FMA in this profile).
      double lanes[2]{};Eigen::Index j=0;
      for(;j+8<=n;j+=8)for(int k=0;k<2;++k)
        lanes[k]=a(i,j+k)*delta(t,j+k)+(a(i,j+2+k)*delta(t,j+2+k)+
          (a(i,j+4+k)*delta(t,j+4+k)+(a(i,j+6+k)*delta(t,j+6+k)+lanes[k])));
      for(;j<n;j+=2)for(int k=0;k<2;++k)
        lanes[k]+=j+k<n?a(i,j+k)*delta(t,j+k):0.;
      rhs[t*n+i]=0.+(lanes[0]+lanes[1]);
      bands(bandwidth,t*n+i)+=lambda*(b0[t]*squared[i]);
      if(t>=1)bands(bandwidth-n,t*n+i)=lambda*(b1[t-1]*squared[i]);
      if(t>=2)bands(0,t*n+i)=lambda*squared[i];
    }
  }
  if(!bands.allFinite()||!rhs.allFinite())
    throw std::invalid_argument("nonfinite information system");
  const char upper='U';int info=0;
  htmr_emr_scipy_dpbsv_(&upper,&count,&bandwidth,&one,bands.data(),&rows,rhs.data(),&count,&info);
  if(info)throw std::runtime_error("information smoother Cholesky failed: "+std::to_string(info));
  Eigen::MatrixXd out(T,n);
  for(Eigen::Index t=0;t<T;++t)for(Eigen::Index j=0;j<n;++j)out(t,j)=rhs[t*n+j];
  return out;
}
}
