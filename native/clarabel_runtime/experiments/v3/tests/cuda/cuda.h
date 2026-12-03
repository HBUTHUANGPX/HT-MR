#pragma once
// Minimal declaration-only CPU test double. Not a CUDA SDK header or real driver ABI.
#include <stddef.h>
#include <stdint.h>
#define CUDAAPI
using CUdevice=int;
using CUdeviceptr=uintptr_t;
using CUcontext=struct MockContext*;
using CUmodule=struct MockModule*;
using CUfunction=struct MockFunction*;
using CUstream=struct MockStream*;
using CUresult=int;
constexpr int CUDA_SUCCESS=0,CUDA_ERROR_OUT_OF_MEMORY=2,CUDA_ERROR_NOT_FOUND=500;
constexpr unsigned CU_STREAM_NON_BLOCKING=1;
extern "C" {
CUresult cuInit(unsigned);
CUresult cuDeviceGet(CUdevice*,int);
CUresult cuDevicePrimaryCtxRetain(CUcontext*,CUdevice);
CUresult cuDevicePrimaryCtxRelease(CUdevice);
CUresult cuCtxPushCurrent(CUcontext);
CUresult cuCtxPopCurrent(CUcontext*);
CUresult cuModuleLoad(CUmodule*,const char*);
CUresult cuModuleUnload(CUmodule);
CUresult cuModuleGetFunction(CUfunction*,CUmodule,const char*);
CUresult cuStreamCreate(CUstream*,unsigned);
CUresult cuStreamDestroy(CUstream);
CUresult cuStreamSynchronize(CUstream);
CUresult cuMemAlloc(CUdeviceptr*,size_t);
CUresult cuMemAllocHost(void**,size_t);
CUresult cuMemFree(CUdeviceptr);
CUresult cuMemFreeHost(void*);
CUresult cuMemcpyHtoDAsync(CUdeviceptr,const void*,size_t,CUstream);
CUresult cuMemcpyDtoDAsync(CUdeviceptr,CUdeviceptr,size_t,CUstream);
CUresult cuMemcpyDtoHAsync(void*,CUdeviceptr,size_t,CUstream);
CUresult cuGetErrorName(CUresult,const char**);
CUresult cuLaunchKernel(CUfunction,unsigned,unsigned,unsigned,unsigned,unsigned,unsigned,unsigned,CUstream,void**,void**);
}
