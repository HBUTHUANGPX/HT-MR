#pragma once
#include "common/runtime_library.hpp"
#include <Eigen/Core>
#include <dlfcn.h>
#include <link.h>
#include <stdexcept>
#include <vector>
namespace htmr::emr::surface_detail {
// JAX CPU solve lowers to getrf, pivot gather, lower/unit TRSM, upper TRSM.
// GESV/GETRS may use a different vector BLAS path. Keep the original calls.
inline Eigen::VectorXd lapack_solve(Eigen::MatrixXd a,Eigen::VectorXd b){
 using Getrf=void(*)(const int*,const int*,double*,const int*,int*,int*);
 using Trsm=void(*)(const char*,const char*,const char*,const char*,const int*,const int*,const double*,const double*,const int*,double*,const int*);
 struct Runtime {Getrf getrf;Trsm trsm;Runtime(){
   auto path=htmr::runtime::library("emr-scipy","HTMR_EMR_SCIPY_BLAS_LIBRARY");
   void*h=dlmopen(LM_ID_NEWLM,path.c_str(),RTLD_NOW|RTLD_LOCAL);
   if(!h)throw std::runtime_error("surface solve: pinned LAPACK load failed");
   getrf=reinterpret_cast<Getrf>(dlsym(h,"scipy_dgetrf_"));
   trsm=reinterpret_cast<Trsm>(dlsym(h,"scipy_dtrsm_"));
   if(!getrf||!trsm)throw std::runtime_error("surface solve: missing LAPACK symbols");
 }};static Runtime runtime;
 int n=a.rows(),one=1,info=0;if(a.cols()!=n||b.size()!=n)throw std::invalid_argument("surface solve dimensions");
 std::vector<int> piv(n);runtime.getrf(&n,&n,a.data(),&n,piv.data(),&info);
 if(info)throw std::runtime_error("surface solve: singular matrix");
 for(int i=0;i<n;++i)std::swap(b[i],b[piv[i]-1]);
 double alpha=1;char side='L',lower='L',upper='U',trans='N',unit='U',nonunit='N';
 runtime.trsm(&side,&lower,&trans,&unit,&n,&one,&alpha,a.data(),&n,b.data(),&n);
 runtime.trsm(&side,&upper,&trans,&nonunit,&n,&one,&alpha,a.data(),&n,b.data(),&n);
 if(!b.allFinite())throw std::runtime_error("surface solve: nonfinite result");return b;
}
}
