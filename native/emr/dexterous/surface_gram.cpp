#include "surface_gram.hpp"
#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstdint>
#include <sched.h>
#include <xmmintrin.h>
// Isolate Eigen instantiations from the rest of the binary, whose vector ABI
// need not use AVX. Mixing the two sets of weak template symbols is unsafe.
#define Eigen HtmrSurfaceEigen
#define EIGEN_USE_THREADS
#include <Eigen/Core>
#include <unsupported/Eigen/CXX11/Tensor>
#if EIGEN_WORLD_VERSION != 3 || EIGEN_MAJOR_VERSION != 4 || EIGEN_MINOR_VERSION != 0
#error "The verified XLA AVX Gram profile requires Eigen 3.4.0"
#endif
namespace htmr::emr::surface_detail {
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

struct FloatingScope {unsigned old=_mm_getcsr();FloatingScope(){_mm_setcsr(old|0x8040);}~FloatingScope(){_mm_setcsr(old);}};
struct SurfaceEnvironment: HtmrSurfaceEigen::StlThreadEnvironment {
 void ExecuteTask(const Task& t){FloatingScope scope;t.f();}
};
struct GramContext {
 const int threads=concurrency();
 HtmrSurfaceEigen::ThreadPoolTempl<SurfaceEnvironment> pool{threads};
 HtmrSurfaceEigen::ThreadPoolDevice device{&pool,threads};
};
GramContext& context(){static GramContext instance;return instance;}

template<int Alignment>
void contract(const double*weighted,double*output,std::ptrdiff_t rows,std::ptrdiff_t cols){
 FloatingScope scope;
 using namespace HtmrSurfaceEigen;
 // DotThunk swaps row-major operands. Both sides are the original W buffer;
 // the right operand is logically transposed, not materialized in a new layout.
 TensorMap<Tensor<const double,2>,Alignment> lhs(weighted,cols,rows),rhs(weighted,cols,rows);
 TensorMap<Tensor<double,2>,Alignment> result(output,cols,cols);
 std::array<Tensor<double,2>::DimensionPair,1> dimensions{{{1,1}}};
 Notification done;
 result.device(context().device,[&done]{done.Notify();})=lhs.contract(rhs,dimensions);
 done.Wait();
}
}
void surface_avx_gram(const double*weighted,double*output,std::ptrdiff_t rows,std::ptrdiff_t cols){
 // Match TypedMatMul's alignment dispatch. Eigen itself chooses outer/inner
 // sharding and the reduction tree for every shape; no fixture-sized cutoffs.
 if(reinterpret_cast<std::uintptr_t>(weighted)%16==0&&reinterpret_cast<std::uintptr_t>(output)%16==0)
  contract<HtmrSurfaceEigen::Aligned16>(weighted,output,rows,cols);
 else contract<HtmrSurfaceEigen::Unaligned>(weighted,output,rows,cols);
}
}
