#pragma once
#include "surface_gram.hpp"
#include <Eigen/Core>
#include <cmath>
#include <stdexcept>

namespace htmr::emr::surface_detail {
// Original surface batches have 16 or 64 frames. Their transposed GEMV
// lowers to column-major tiled GEMV: lanes are output coordinates, with
// sequential FMA along the contraction, not a horizontal vector reduction.
inline Eigen::VectorXd batched_transposed_gemv(const Eigen::MatrixXd& a,
                                              const Eigen::VectorXd& b) {
  if(a.rows()!=b.size())throw std::invalid_argument("surface GEMV dimensions");
  Eigen::VectorXd out(a.cols());
  for(Eigen::Index j=0;j<a.cols();++j){
    double value=0.;
    for(Eigen::Index k=0;k<a.rows();++k)value=std::fma(a(k,j),b[k],value);
    out[j]=value;
  }
  return out;
}

inline Eigen::MatrixXd batched_gram(const Eigen::MatrixXd& j) {
  const auto rows=j.rows(),n=j.cols();
  Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor> packed=j,h(n,n);
  // Original XLA CPU dot dispatch, shared with the verified DiffIK kernel.
  if(n>3&&rows>3&&(rows>128||n>32))
    surface_avx_gram(packed.data(),h.data(),rows,n);
  else {
    h.setZero();
    for(Eigen::Index a=0;a<n;++a)for(Eigen::Index b=0;b<n;++b)
      for(Eigen::Index k=0;k<rows;++k)h(a,b)=std::fma(j(k,a),j(k,b),h(a,b));
  }
  h.diagonal().array()+=1e-6;
  return h;
}
}
