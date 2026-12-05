#include "matrix_projection.hpp"
#include <cstdint>
#include <cmath>
#include <stdexcept>
#include <vector>
#ifdef HTMR_EMR_NUMPY_LAPACK
extern "C" void scipy_dgesdd_64_(const char*,const int64_t*,const int64_t*,double*,const int64_t*,double*,double*,const int64_t*,double*,const int64_t*,double*,const int64_t*,int64_t*,int64_t*);
#endif
namespace htmr::emr::detail {
Eigen::Matrix3d project_rotation(const Eigen::Matrix3d& input){
#ifndef HTMR_EMR_NUMPY_LAPACK
 throw std::invalid_argument("nonorthogonal rotation input requires HTMR_EMR_NUMPY_LAPACK_LIBRARY");
#else
 int64_t n=3,info=0,lwork=-1,iwork[24];double a[9],u[9],vt[9],s[3],query;
 for(int i=0;i<3;++i)for(int j=0;j<3;++j)a[j*3+i]=input(i,j);
 const char job='S';
 scipy_dgesdd_64_(&job,&n,&n,a,&n,s,u,&n,vt,&n,&query,&lwork,iwork,&info);
 if(info||!std::isfinite(query)||query<1)throw std::runtime_error("rotation SVD workspace query failed");
 lwork=static_cast<int64_t>(query);std::vector<double> work(lwork);
 scipy_dgesdd_64_(&job,&n,&n,a,&n,s,u,&n,vt,&n,work.data(),&lwork,iwork,&info);
 if(info)throw std::runtime_error("rotation SVD did not converge");
 Eigen::Matrix3d result;
 // NumPy's three-by-three matmul uses a fused inner product on this profile.
 for(int i=0;i<3;++i)for(int j=0;j<3;++j){double sum=0.;for(int k=0;k<3;++k)sum=std::fma(u[k*3+i],vt[j*3+k],sum);result(i,j)=sum;}
 return result;
#endif
}
}
