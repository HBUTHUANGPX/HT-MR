#include "umr/aten_runtime.hpp"
#include <ATen/ATen.h>
#include <ATen/DeviceAccelerator.h>
#include <iostream>
#include <stdexcept>
namespace umr {
int device_self_test(bool require_cuda) {
  initialize_aten_runtime();
  auto options=at::TensorOptions().dtype(at::kDouble).device(at::kCPU);
  auto x=at::arange(6,options).reshape({2,3});
  auto expected=at::tensor({5.,14.,14.,50.},options).reshape({2,2});
  if(!at::equal(at::mm(x,x.t()),expected))throw std::runtime_error("CPU matrix self-test failed");
  auto count=at::hasCUDA()?at::accelerator::deviceCount():0;
  if(require_cuda && count==0)throw std::runtime_error("CUDA device required but unavailable");
  if(require_cuda){
    auto gpu=x.to(at::kCUDA);
    if(!gpu.is_cuda())throw std::runtime_error("CUDA allocation did not use CUDA");
    auto result=at::mm(gpu,gpu.t()).to(at::kCPU);
    if(!at::equal(result,expected))throw std::runtime_error("CUDA matrix self-test failed");
  }
  std::cout<<"{\"cpu_operator_pass\":true,\"cuda_device_count\":"<<int(count)
    <<",\"cuda_operator_tested\":"<<(require_cuda?"true":"false")
    <<",\"max_abs_error\":0}\n";
  return 0;
}
}
