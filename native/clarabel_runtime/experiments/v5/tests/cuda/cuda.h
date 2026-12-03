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
using CUevent=struct MockEvent*;
using CUstream=struct MockStream*;
using CUresult=int;
constexpr int CUDA_SUCCESS=0,CUDA_ERROR_OUT_OF_MEMORY=2,CUDA_ERROR_NOT_FOUND=500;
constexpr unsigned CU_STREAM_NON_BLOCKING=1;
constexpr unsigned CU_EVENT_BLOCKING_SYNC=1,CU_EVENT_DISABLE_TIMING=2;
extern "C" {
CUresult cuEventCreate(CUevent*,unsigned);
CUresult cuEventRecord(CUevent,CUstream);
CUresult cuEventSynchronize(CUevent);
CUresult cuEventDestroy(CUevent);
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
