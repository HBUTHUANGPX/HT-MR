#include "xla_gram.hpp"
#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstdint>
#include <sched.h>
// Isolate Eigen instantiations from the rest of the binary, whose vector ABI
// need not use AVX. Mixing the two sets of weak template symbols is unsafe.
#define Eigen HtmrXlaEigen
#define EIGEN_USE_THREADS
#include <Eigen/Core>
#include <unsupported/Eigen/CXX11/Tensor>
#if EIGEN_WORLD_VERSION != 3 || EIGEN_MAJOR_VERSION != 4 || EIGEN_MINOR_VERSION != 0
#error "The verified XLA AVX Gram profile requires Eigen 3.4.0"
#endif
namespace htmr::emr::detail {
namespace {
bool ascii_space(char c){return c==' '||c=='\t'||c=='\n'||c=='\r'||c=='\f'||c=='\v';}

// OpenXLA 3cc8846c: pjrt/utils.cc DefaultThreadPoolSize, cpu/cpu_client.cc
// kMaxIntraOpThreads, and tsl/platform/default/port.cc NumSchedulableCPUs.
// This is the one-device PJRT profile. The old xla_cpu_multi_thread_eigen flag
// does not remove the thread-pool device passed by the newer DotThunk runtime.
int concurrency(){
 for(const char*name:{"PJRT_NPROC","NPROC"})if(const char*value=std::getenv(name)){
  char*end=nullptr;errno=0;const long parsed=std::strtol(value,&end,10);
  if(end==value||errno==ERANGE||parsed<INT_MIN||parsed>INT_MAX)continue;
  while(ascii_space(*end))++end;
  if(*end=='\0')return std::clamp(static_cast<int>(parsed),1,256);
 }
 for(int cpus=1024;cpus<INT_MAX/2;cpus*=2){
  const auto bytes=CPU_ALLOC_SIZE(cpus);cpu_set_t*mask=CPU_ALLOC(cpus);
  if(!mask)break;
  const int status=sched_getaffinity(0,bytes,mask),error=errno;
  const int count=status==0?CPU_COUNT_S(bytes,mask):0;CPU_FREE(mask);
  if(status==0)return std::clamp(count,1,256);
  if(error!=EINVAL)break;
 }
 return 4; // Same fallback as tsl::port::NumSchedulableCPUs.
}

struct GramContext {
 const int threads=concurrency();
 HtmrXlaEigen::ThreadPool pool{threads};
 HtmrXlaEigen::ThreadPoolDevice device{&pool,threads};
};
GramContext& context(){static GramContext instance;return instance;}

template<int Alignment>
void contract(const double*weighted,double*output,std::ptrdiff_t rows,std::ptrdiff_t cols){
 using namespace HtmrXlaEigen;
 // DotThunk swaps row-major operands. Both sides are the original W buffer;
 // the right operand is logically transposed, not materialized in a new layout.
 TensorMap<Tensor<const double,2>,Alignment> lhs(weighted,cols,rows),rhs(weighted,cols,rows);
 TensorMap<Tensor<double,2>,Alignment> result(output,cols,cols);
 std::array<Tensor<double,2>::DimensionPair,1> dimensions{{{1,1}}};
 // Empirically bitwise equal to the pool kernel in this bounded region
 // (Eigen 3.4.0, AVX, aligned and unaligned inputs). Larger shapes can
 // shard the contraction dimension and change the reduction tree.
 if(rows>=4&&rows<=256&&cols>=4&&cols<=41){
  result.device(DefaultDevice())=lhs.contract(rhs,dimensions);
  return;
 }
 Notification done;
 result.device(context().device,[&done]{done.Notify();})=lhs.contract(rhs,dimensions);
 done.Wait();
}
}
void xla_avx_gram(const double*weighted,double*output,std::ptrdiff_t rows,std::ptrdiff_t cols){
 // Keep the PJRT concurrency fixed at first use, including fast-path calls.
 (void)context();
 // Match TypedMatMul's alignment dispatch. Outside the verified region,
 // preserve the pool's blocking, sharding and reduction tree.
 if(reinterpret_cast<std::uintptr_t>(weighted)%16==0&&reinterpret_cast<std::uintptr_t>(output)%16==0)
  contract<HtmrXlaEigen::Aligned16>(weighted,output,rows,cols);
 else contract<HtmrXlaEigen::Unaligned>(weighted,output,rows,cols);
}
}
