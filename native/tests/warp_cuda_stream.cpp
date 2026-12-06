// Usage: umr-test-warp-cuda-stream WARP_ROOT KERNEL_SOURCES CACHE_ROOT
// Native CPU/CUDA stream integration test, not an original-output oracle.
#include "umr/aten_runtime.hpp"
#include "umr/test_thread_profile.hpp"
#include "umr/warp_alignment.hpp"
#include <c10/cuda/CUDAGuard.h>
#include <c10/cuda/CUDAFunctions.h>
#include <c10/cuda/CUDAStream.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
void require(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}
struct Inputs {
  at::Tensor target, source, offsets, counts, single_target, single_source;
};

// Each group spans 3D and has a positive determinant. A proper quarter-turn
// produces nonzero, nonidentity results without singular/fallback ambiguity.
// All creation and arithmetic run on the caller's current device stream.
Inputs inputs(at::Device device, int iteration) {
  auto options = at::TensorOptions().device(device).dtype(at::kFloat);
  auto eye = at::eye(3, options);
  auto source = at::cat({eye, eye * 2, eye * 3}, 0).contiguous();
  source = source * (1.0 + iteration * 0.125);
  auto rotation = at::stack({-eye.select(0, 1), eye.select(0, 0), eye.select(0, 2)}, 0);
  auto target = at::matmul(source, rotation.transpose(0, 1)).contiguous();
  auto offsets = at::arange(3, options.dtype(at::kInt)) * 3;
  auto counts = at::full({3}, 3, options.dtype(at::kInt));
  // Separate nonparallel, non-antiparallel pairs for Rodrigues.
  auto single_source = at::stack({eye.select(0,0), eye.select(0,1), eye.select(0,2)},0);
  auto single_target = at::stack({eye.select(0,1), eye.select(0,2), eye.select(0,0)},0);
  return {target, source, offsets, counts, single_target, single_source};
}

// Materialize a dependent ATen operation on the guarded stream immediately
// after Warp, before any unrelated .item(), align fallback or device sync can
// accidentally mask a launch on the wrong stream. Keep this snapshot immutable.
at::Tensor consume(const at::Tensor& result) {
  return (result * 2.0 + 0.25).contiguous();
}

void compare(const std::string& label, const at::Tensor& actual,
             const at::Tensor& expected, at::Device device, double& maximum) {
  require(actual.device() == device, label + ": output device");
  require(actual.scalar_type() == at::kFloat && expected.scalar_type() == at::kFloat,
          label + ": float32 dtype");
  require(actual.sizes() == expected.sizes() && actual.numel() > 0, label + ": shape");
  auto host = actual.to(at::kCPU); // terminal transfer, on the guarded stream
  require(at::isfinite(host).all().item<bool>() && at::isfinite(expected).all().item<bool>(),
          label + ": nonfinite output");
  const double error = (host.to(at::kDouble) - expected.to(at::kDouble)).abs().max().item<double>();
  const double scale = expected.abs().max().item<double>();
  // FP32 Warp CPU and CUDA kernels may differ through FMA. This is a stream
  // integration check, not a byte-exact numerical acceptance gate.
  require(error <= 2e-5 + 2e-5 * scale, label + ": CPU/CUDA mismatch " + std::to_string(error));
  maximum = std::max(maximum, error);
}

struct Expected { at::Tensor covariance, raw, aligned, rod; };
Expected reference(umr::WarpAlignment& cpu, int iteration) {
  auto in = inputs(at::Device(at::kCPU), iteration);
  auto [cov, raw] = cpu.raw_align(in.target, in.source, in.offsets, in.counts);
  auto aligned = cpu.align(in.target, in.source, in.offsets, in.counts);
  auto rod = cpu.rodrigues(in.single_target, in.single_source);
  for (const auto& value : {cov,raw,aligned,rod}) {
    require(value.sizes() == at::IntArrayRef({3,3,3}), "CPU fixture shape");
    require(at::isfinite(value).all().item<bool>() && value.abs().max().item<double>() > 0.5,
            "CPU fixture must have finite nontrivial output");
  }
  return {consume(cov), consume(raw), consume(aligned), consume(rod)};
}
} // namespace

int main(int argc, char** argv) {
  try {
    require(argc == 4, "usage: WARP_ROOT KERNEL_SOURCES CACHE_ROOT");
    umr::initialize_aten_runtime();
    umr::test::require_ambient16(__FILE__);
    require(c10::cuda::device_count() > 0, "CUDA required; this test must not silently skip");
    const std::filesystem::path bundle=argv[1], sources=argv[2], cache=argv[3];
    umr::WarpAlignment cpu(bundle, sources, cache / "cpu", at::Device(at::kCPU));
    constexpr int repetitions = 8;
    std::vector<Expected> expected;
    for (int i=0;i<repetitions;++i) expected.push_back(reference(cpu,i));

    // Explicitly select device zero so bare cuda resolves deterministically.
    // The device guard restores any caller device at scope exit.
    c10::cuda::CUDAGuard device_guard(c10::Device(c10::kCUDA,0));
    const auto previous = c10::cuda::getCurrentCUDAStream(0);
    auto first = c10::cuda::getStreamFromPool(false,0);
    auto second = c10::cuda::getStreamFromPool(false,0);
    require(first != second, "pool must supply distinct streams");
    require(first != c10::cuda::getDefaultCUDAStream(0) &&
            second != c10::cuda::getDefaultCUDAStream(0), "pool supplied default stream");
    double maximum=0;
    size_t comparisons=0;
    for (const std::string spelling : {"cuda", "cuda:0"}) {
      // Constructor itself runs under a nondefault stream. Subsequent calls
      // alternate streams to catch implementations caching the constructor stream.
      c10::cuda::CUDAStreamGuard construction_guard(first);
      umr::WarpAlignment gpu(bundle, sources, cache / "cuda", at::Device(spelling));
      require(c10::cuda::getCurrentCUDAStream(0)==first,"constructor changed current stream");
      for (int i=0;i<repetitions;++i) {
        auto stream = i%2 ? second : first;
        {
          c10::cuda::CUDAStreamGuard stream_guard(stream);
          auto in = inputs(c10::Device(c10::kCUDA,0),i);
          auto [cov,raw] = gpu.raw_align(in.target,in.source,in.offsets,in.counts);
          auto consumed_cov=consume(cov), consumed_raw=consume(raw);
          // Check raw results before align's synchronous validity check.
          compare(spelling+" covariance",consumed_cov,expected[i].covariance,
                  c10::Device(c10::kCUDA,0),maximum);
          compare(spelling+" raw",consumed_raw,expected[i].raw,
                  c10::Device(c10::kCUDA,0),maximum);
          // Recreate inputs so each API sees work produced on the active stream.
          auto rod_in=inputs(c10::Device(c10::kCUDA,0),i);
          auto rod=consume(gpu.rodrigues(rod_in.single_target,rod_in.single_source));
          compare(spelling+" rodrigues",rod,expected[i].rod,c10::Device(c10::kCUDA,0),maximum);
          auto align_in=inputs(c10::Device(c10::kCUDA,0),i);
          auto aligned=consume(gpu.align(align_in.target,align_in.source,align_in.offsets,align_in.counts));
          compare(spelling+" align",aligned,expected[i].aligned,c10::Device(c10::kCUDA,0),maximum);
          require(c10::cuda::getCurrentCUDAStream(0)==stream,"Warp changed current stream");
          stream.synchronize(); // finish all work before releasing tensors/module
          comparisons+=4;
        }
        require(c10::cuda::getCurrentCUDAStream(0)==first,"nested stream guard did not restore");
      }
    }
    require(c10::cuda::getCurrentCUDAStream(0)==previous,"construction guard did not restore");
    std::cout << "PASS warp CUDA nondefault streams: devices=cuda,cuda:0 streams=2 comparisons="
              << comparisons << " max_abs=" << maximum << '\n';
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
