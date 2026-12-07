#include <cuda.h>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>
#include "cuda_syntax.cpp"

extern "C" {
CUresult CUDAAPI cuEventCreate(CUevent *event,unsigned flags) {
  if(flags!=(CU_EVENT_BLOCKING_SYNC|CU_EVENT_DISABLE_TIMING)) return CUDA_ERROR_NOT_FOUND;
  *event=reinterpret_cast<CUevent>(1); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuEventRecord(CUevent,CUstream) {return CUDA_SUCCESS;}
CUresult CUDAAPI cuEventSynchronize(CUevent) {return CUDA_SUCCESS;}
CUresult CUDAAPI cuEventDestroy(CUevent) {return CUDA_SUCCESS;}

CUresult CUDAAPI cuInit(unsigned) { return CUDA_SUCCESS; }
CUresult CUDAAPI cuDeviceGet(CUdevice *dev, int ordinal) { *dev = ordinal; return CUDA_SUCCESS; }
CUresult CUDAAPI cuDevicePrimaryCtxRetain(CUcontext *ctx, CUdevice) {
  *ctx = reinterpret_cast<CUcontext>(1); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuDevicePrimaryCtxRelease(CUdevice) { return CUDA_SUCCESS; }
CUresult CUDAAPI cuCtxPushCurrent(CUcontext) { return CUDA_SUCCESS; }
CUresult CUDAAPI cuCtxPopCurrent(CUcontext *ctx) { *ctx = nullptr; return CUDA_SUCCESS; }
CUresult CUDAAPI cuModuleLoad(CUmodule *m, const char *) {
  *m = reinterpret_cast<CUmodule>(1); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuModuleUnload(CUmodule) { return CUDA_SUCCESS; }
CUresult CUDAAPI cuModuleGetFunction(CUfunction *f, CUmodule, const char *name) {
  if (std::strcmp(name, "qdldl_probe_v5")) return CUDA_ERROR_NOT_FOUND;
  *f = reinterpret_cast<CUfunction>(1); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuStreamCreate(CUstream *s, unsigned) {
  *s = reinterpret_cast<CUstream>(1); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuStreamDestroy(CUstream) { return CUDA_SUCCESS; }
CUresult CUDAAPI cuStreamSynchronize(CUstream) { return CUDA_SUCCESS; }
CUresult CUDAAPI cuMemAlloc(CUdeviceptr *out, size_t bytes) {
  *out = reinterpret_cast<CUdeviceptr>(std::malloc(bytes));
  return *out ? CUDA_SUCCESS : CUDA_ERROR_OUT_OF_MEMORY;
}
CUresult CUDAAPI cuMemAllocHost(void **out, size_t bytes) {
  *out = std::malloc(bytes); return *out ? CUDA_SUCCESS : CUDA_ERROR_OUT_OF_MEMORY;
}
CUresult CUDAAPI cuMemFree(CUdeviceptr ptr) {
  std::free(reinterpret_cast<void *>(ptr)); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuMemFreeHost(void *ptr) {
  std::free(ptr); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuMemcpyHtoDAsync(CUdeviceptr dest, const void *src, size_t bytes, CUstream) {
  std::memcpy(reinterpret_cast<void *>(dest), src, bytes); return CUDA_SUCCESS;
}
CUresult CUDAAPI cuMemcpyDtoDAsync(CUdeviceptr dest, CUdeviceptr src, size_t bytes, CUstream) {
  std::memcpy(reinterpret_cast<void *>(dest), reinterpret_cast<const void *>(src), bytes);
  return CUDA_SUCCESS;
}
CUresult CUDAAPI cuMemcpyDtoHAsync(void *dest, CUdeviceptr src, size_t bytes, CUstream) {
  std::memcpy(dest, reinterpret_cast<const void *>(src), bytes);
  const auto *corrupt=std::getenv("UMR_MOCK_CORRUPT");
  if(corrupt && std::strcmp(corrupt,"trace") && bytes>=4*sizeof(Word)) static_cast<Word*>(dest)[3]^=1;
  return CUDA_SUCCESS;
}
CUresult CUDAAPI cuGetErrorName(CUresult, const char **name) { *name = "mock"; return CUDA_SUCCESS; }
CUresult CUDAAPI cuLaunchKernel(CUfunction, unsigned grid_x, unsigned, unsigned,
                                unsigned block_x, unsigned, unsigned,
                                unsigned, CUstream, void **args, void **) {
  static std::mutex launch_mutex;
  std::lock_guard lock(launch_mutex);
  MockBarrier barrier(static_cast<std::ptrdiff_t>(block_x));
  mock_block_barrier=&barrier;
  // Execute blocks serially in the CPU mock so function-static __shared__ storage
  // represents one block. All threads within a block run concurrently.
  for (unsigned block=0;block<grid_x;++block) {
    std::vector<std::thread> workers;
    for(unsigned lane=0;lane<block_x;++lane) workers.emplace_back([&,block,lane] {
      blockIdx.x=block;blockDim.x=block_x;threadIdx.x=lane;
      qdldl_probe_v5(reinterpret_cast<Word *>(*static_cast<CUdeviceptr *>(args[0])),
                      reinterpret_cast<const Word *>(*static_cast<CUdeviceptr *>(args[1])),
                      reinterpret_cast<Word *>(*static_cast<CUdeviceptr *>(args[2])),
                      *static_cast<Word *>(args[3]));
    });
    for(auto &worker:workers)worker.join();
  }
  const auto *corrupt=std::getenv("UMR_MOCK_CORRUPT");
  const auto *descriptor=reinterpret_cast<const Word *>(*static_cast<CUdeviceptr *>(args[1]));
  auto *output=reinterpret_cast<Word *>(*static_cast<CUdeviceptr *>(args[2]));
  if(corrupt && !std::strcmp(corrupt,"trace") && *static_cast<Word*>(args[3]) && descriptor[0]==3 && descriptor[22]) {
    const Word n=descriptor[1],offset=descriptor[8],width=3+3*n;
    if(output[offset+1]>=2) output[offset+width+width+1]^=1;
  }
  return CUDA_SUCCESS;
}
}
