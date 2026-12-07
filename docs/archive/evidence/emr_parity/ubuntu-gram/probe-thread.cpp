#define EIGEN_USE_THREADS
#include "/home/ubuntu/HPX_LOCO_2/HT-MR/native/emr/diffik/xla_gram.hpp"
// Isolate Eigen instantiations from the rest of the binary, whose vector ABI
// need not use AVX. Mixing the two sets of weak template symbols is unsafe.
#define Eigen HtmrXlaEigen
#include <Eigen/Core>
#include <unsupported/Eigen/CXX11/Tensor>
#if 0
#error "The verified XLA AVX Gram profile requires Eigen 3.4.0"
#endif
static int probe_threads=1;
namespace htmr::emr::detail {
void xla_avx_gram(const double*weighted,double*output,std::ptrdiff_t rows,std::ptrdiff_t cols){
 using namespace HtmrXlaEigen;
 using Row=Matrix<double,Dynamic,Dynamic,RowMajor>;
 Map<const Row> w(weighted,rows,cols);Row transposed=w.transpose();
 // XLA's row-major dot swaps operands and dimensions before its column-major
 // Eigen Tensor contraction (openxla 3cc8846c, runtime/dot_lib.h).
 TensorMap<Tensor<const double,2>> lhs(weighted,cols,rows),rhs(weighted,cols,rows);
 TensorMap<Tensor<double,2>> result(output,cols,cols);
 std::array<Tensor<double,2>::DimensionPair,1> dimensions{{{1,1}}};
 ThreadPool pool(probe_threads);ThreadPoolDevice device(&pool,probe_threads);result.device(device)=lhs.contract(rhs,dimensions);
}
}

extern "C" void gram(const double*a,double*b,long k,long n){htmr::emr::detail::xla_avx_gram(a,b,k,n);}
extern "C" void cache(long l1,long l2,long l3){HtmrXlaEigen::setCpuCacheSizes(l1,l2,l3);}
extern "C" void blocking(long k,long n,long*out){using namespace HtmrXlaEigen;out[0]=l1CacheSize();out[1]=l2CacheSize();out[2]=l3CacheSize();internal::TensorContractionBlocking<double,double,double,long> b(k,n,n);out[3]=b.kc();out[4]=b.mc();out[5]=b.nc();}

extern "C" void threads(int n){probe_threads=n;}
