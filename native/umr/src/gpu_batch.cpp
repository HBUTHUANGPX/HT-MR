#include "umr/gpu_batch.hpp"

#include <cuda.h>

#include <atomic>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

namespace umr {
namespace {

void check(CUresult result, const char *operation) {
  if (result == CUDA_SUCCESS)
    return;
  const char *name = nullptr;
  cuGetErrorName(result, &name);
  throw std::runtime_error(std::string(operation) + ": " +
                           (name ? name : std::to_string(result)));
}

class CurrentContext {
public:
  explicit CurrentContext(CUcontext context) {
    check(cuCtxPushCurrent(context), "cuCtxPushCurrent");
  }
  ~CurrentContext() {
    CUcontext previous = nullptr;
    cuCtxPopCurrent(&previous);
  }
  CurrentContext(const CurrentContext &) = delete;
  CurrentContext &operator=(const CurrentContext &) = delete;
};

std::atomic<std::uint64_t> next_owner{1};

} // namespace

int visible_cuda_device_count() {
  check(cuInit(0), "cuInit");
  int count = 0;
  check(cuDeviceGetCount(&count), "cuDeviceGetCount");
  return count;
}

struct GpuBatchContext::Impl {
  const std::uint64_t owner = next_owner.fetch_add(1);
  std::uint64_t generation = 0;
  CUdevice device{};
  CUcontext context = nullptr;
  CUmodule module = nullptr;
  CUfunction kernel = nullptr;
  CUstream stream = nullptr;
  CUevent event = nullptr;
  CUdeviceptr gpu = 0;
  void *host = nullptr;
  std::size_t capacity = 0;
  std::size_t output_offset = 0;
  std::size_t output_size = 0;
  unsigned max_problems = 0;
  bool pending = false;
  bool failed = false;

  ~Impl() {
    if (!context)
      return;
    if (cuCtxPushCurrent(context) == CUDA_SUCCESS) {
      if (stream)
        cuStreamSynchronize(stream);
      if (event)
        cuEventDestroy(event);
      if (stream)
        cuStreamDestroy(stream);
      if (gpu)
        cuMemFree(gpu);
      if (host)
        cuMemFreeHost(host);
      if (module)
        cuModuleUnload(module);
      CUcontext previous = nullptr;
      cuCtxPopCurrent(&previous);
    }
    cuDevicePrimaryCtxRelease(device);
  }

  void reserve(std::size_t bytes) {
    if (capacity >= bytes)
      return;
    capacity = 0;
    if (gpu) {
      check(cuMemFree(gpu), "cuMemFree");
      gpu = 0;
    }
    if (host) {
      check(cuMemFreeHost(host), "cuMemFreeHost");
      host = nullptr;
    }
    check(cuMemAlloc(&gpu, bytes), "cuMemAlloc");
    check(cuMemAllocHost(&host, bytes), "cuMemAllocHost");
    capacity = bytes;
  }
};

GpuBatchContext::GpuBatchContext(const std::filesystem::path &cubin, int device)
    : impl_(std::make_unique<Impl>()) {
  auto &s = *impl_;
  check(cuInit(0), "cuInit");
  check(cuDeviceGet(&s.device, device), "cuDeviceGet");
  int max_problems = 0;
  check(cuDeviceGetAttribute(&max_problems, CU_DEVICE_ATTRIBUTE_MAX_GRID_DIM_X,
                             s.device), "cuDeviceGetAttribute");
  s.max_problems = static_cast<unsigned>(max_problems);
  CUcontext context = nullptr;
  check(cuDevicePrimaryCtxRetain(&context, s.device), "cuDevicePrimaryCtxRetain");
  s.context = context;
  CurrentContext current(s.context);
  check(cuModuleLoad(&s.module, cubin.string().c_str()), "cuModuleLoad");
  check(cuModuleGetFunction(&s.kernel, s.module, "normal_jacobian"),
        "cuModuleGetFunction");
  check(cuStreamCreate(&s.stream, CU_STREAM_NON_BLOCKING), "cuStreamCreate");
  check(cuEventCreate(&s.event, CU_EVENT_DISABLE_TIMING), "cuEventCreate");
}

GpuBatchContext::~GpuBatchContext() = default;

GpuBatchContext::Completion GpuBatchContext::submit_normal_jacobian(
    GpuNormalJacobianBatch batch, GpuNormalJacobianArithmetic arithmetic) {
  static_assert(sizeof(unsigned long long) == sizeof(double));
  auto &s = *impl_;
  if (s.pending || s.failed)
    throw std::logic_error("GPU batch context already pending or failed");

  const auto count = batch.problems.size();
  auto mode = static_cast<unsigned>(arithmetic);
  if (count > s.max_problems || batch.normals.size() != 3 * count ||
      mode > static_cast<unsigned>(GpuNormalJacobianArithmetic::fused_first_product))
    throw std::invalid_argument("Invalid GPU normal Jacobian batch");
  std::size_t end = 0;
  for (const auto &problem : batch.problems) {
    if (problem.offset != end || problem.nv < 2 ||
        problem.nv > (batch.rotation_jacobians.size() - end) / 3)
      throw std::invalid_argument("Invalid GPU normal Jacobian problem offset or width");
    end += std::size_t(problem.nv) * 3;
  }
  if (end != batch.rotation_jacobians.size())
    throw std::invalid_argument("Unused GPU normal Jacobian input");

  s.output_size = end;
  if (count) {
    const auto prefix = 4 * count + 1;
    if (end > (std::numeric_limits<std::size_t>::max() / sizeof(double) - prefix) / 2)
      throw std::length_error("GPU normal Jacobian buffer size overflow");
    s.output_offset = (prefix + end) * sizeof(double);
    CurrentContext current(s.context);
    s.reserve(s.output_offset + end * sizeof(double));
    auto *host = static_cast<char *>(s.host);
    for (std::size_t i = 0; i <= count; ++i) {
      const unsigned long long offset = i < count ? batch.problems[i].offset : end;
      std::memcpy(host + i * sizeof(offset), &offset, sizeof(offset));
    }
    auto *normals = host + (count + 1) * sizeof(double);
    std::memcpy(normals, batch.normals.data(), batch.normals.size_bytes());
    std::memcpy(host + prefix * sizeof(double), batch.rotation_jacobians.data(),
                batch.rotation_jacobians.size_bytes());
    auto offsets_gpu = s.gpu;
    auto normals_gpu = s.gpu + (count + 1) * sizeof(double);
    auto rotation_gpu = s.gpu + prefix * sizeof(double);
    auto output_gpu = s.gpu + s.output_offset;
    void *args[] = {&offsets_gpu, &normals_gpu, &rotation_gpu, &output_gpu, &mode};
    try {
      check(cuMemcpyHtoDAsync(s.gpu, s.host, s.output_offset, s.stream),
            "cuMemcpyHtoDAsync");
      check(cuLaunchKernel(s.kernel, static_cast<unsigned>(count), 1, 1, 128, 1, 1,
                           0, s.stream, args, nullptr), "cuLaunchKernel");
      check(cuMemcpyDtoHAsync(static_cast<char *>(s.host) + s.output_offset,
                             output_gpu, end * sizeof(double), s.stream),
            "cuMemcpyDtoHAsync");
      check(cuEventRecord(s.event, s.stream), "cuEventRecord");
    } catch (...) {
      s.failed = true;
      throw;
    }
  }

  s.pending = true;
  return Completion(s.owner, ++s.generation);
}

std::vector<double> GpuBatchContext::wait(Completion completion) {
  auto &s = *impl_;
  if (!s.pending || completion.owner_ != s.owner ||
      completion.generation_ != s.generation)
    throw std::invalid_argument("Invalid GPU normal Jacobian completion token");
  if (!s.output_size) {
    s.pending = false;
    return {};
  }
  CurrentContext current(s.context);
  auto result = cuEventSynchronize(s.event);
  s.pending = false;
  s.failed = result != CUDA_SUCCESS;
  check(result, "cuEventSynchronize");
  std::vector<double> output(s.output_size);
  std::memcpy(output.data(), static_cast<const char *>(s.host) + s.output_offset,
              s.output_size * sizeof(double));
  return output;
}

} // namespace umr
