#include "xla_gram.hpp"
// Isolate Eigen instantiations from the rest of the binary, whose vector ABI
// need not use AVX. Mixing the two sets of weak template symbols is unsafe.
#define Eigen HtmrXlaEigen
#include <Eigen/Core>
#include <unsupported/Eigen/CXX11/Tensor>
#if EIGEN_WORLD_VERSION != 3 || EIGEN_MAJOR_VERSION != 4 || EIGEN_MINOR_VERSION != 0
#error "The verified XLA AVX Gram profile requires Eigen 3.4.0"
#endif
namespace htmr::emr::detail {
void xla_avx_gram(const double*weighted,double*output,std::ptrdiff_t rows,std::ptrdiff_t cols){
 using namespace HtmrXlaEigen;
 using Row=Matrix<double,Dynamic,Dynamic,RowMajor>;
 Map<const Row> w(weighted,rows,cols);Row transposed=w.transpose();
 // XLA's row-major dot swaps operands and dimensions before its column-major
 // Eigen Tensor contraction (openxla 3cc8846c, runtime/dot_lib.h).
 TensorMap<Tensor<const double,2>> lhs(weighted,cols,rows),rhs(transposed.data(),rows,cols);
 TensorMap<Tensor<double,2>> result(output,cols,cols);
 std::array<Tensor<double,2>::DimensionPair,1> dimensions{{{1,0}}};
 result=lhs.contract(rhs,dimensions);
}
}
