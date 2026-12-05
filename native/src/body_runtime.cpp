#include "umr/body_runtime.hpp"
#include "umr/aten_runtime.hpp"
#include "umr/profile.hpp"
#include <ATen/DeviceAccelerator.h>
#include <algorithm>
#include <cstdlib>
#include <iostream>
namespace umr {
namespace {
std::string lower(std::string s) {
  for (auto &c : s)
    c = std::tolower(static_cast<unsigned char>(c));
  return s;
}
bool oom(const std::exception &e) {
  return dynamic_cast<const c10::OutOfMemoryError *>(&e) ||
         lower(e.what()).find("out of memory") != std::string::npos;
}
void clear() {
  if (at::hasCUDA() && at::accelerator::deviceCount())
    at::accelerator::emptyCache();
}
std::string canonical_key(const std::filesystem::path &p) {
  return std::filesystem::weakly_canonical(p).string();
}
} // namespace
at::Device resolve_body_device(std::string requested) {
  initialize_aten_runtime();
  requested = lower(requested.empty() ? "auto" : requested);
  if (requested.starts_with("cuda:"))
    requested = "cuda";
  if (requested == "cpu")
    return at::Device(at::kCPU);
  bool available = at::hasCUDA() && at::accelerator::deviceCount() > 0;
  if (requested == "auto")
    requested = available ? "cuda" : "cpu";
  if (requested == "cuda" && !available) {
    std::cout
        << "[SurfaceRetarget][SMPLX] CUDA unavailable; falling back to CPU.\n";
    requested = "cpu";
  }
  if (requested == "cuda")
    return at::Device(at::kCUDA, at::accelerator::getDeviceIndex());
  if (requested == "cpu")
    return at::Device(at::kCPU);
  throw std::invalid_argument("Unsupported SMPL-X device: " + requested);
}
BodyRuntime::BodyRuntime() : BodyRuntime(nullptr) {}
BodyRuntime::BodyRuntime(std::ostream *log) : log_(log) {
  initialize_aten_runtime();
  const char *value = std::getenv("UMR_SMPLX_MODEL_CACHE_MAX");
  cache_max_ = std::max(1, value ? std::stoi(value) : 2);
}
std::shared_ptr<SmplxModel>
BodyRuntime::cached(const std::filesystem::path &path,
                    const std::string &gender, int batch, at::Device device) {
  Key key{canonical_key(path), lower(gender), batch, device.str()};
  std::shared_ptr<SmplxModel> model;
  auto it = std::find_if(models_.begin(), models_.end(),
                         [&](const Entry &e) { return e.key == key; });
  if (it != models_.end()) {
    model = it->model;
    models_.erase(it);
  } else {
    model = std::make_shared<SmplxModel>(path, device, gender);
    (log_ ? *log_ : std::cout) << "[SurfaceRetarget][SMPLXCache] build gender=" << lower(gender)
              << " batch_size=" << batch << " device=" << device << "\n";
  }
  models_.push_back({key, model});
  while (models_.size() > cache_max_) {
    bool evicted_cuda = std::get<3>(models_.front().key).starts_with("cuda");
    models_.pop_front();
    if (evicted_cuda)
      clear();
  }
  return model;
}
BatchProbe BodyRuntime::probe(const std::filesystem::path &path,
                              const std::string &gender, int maximum,
                              at::Device device) {
  maximum = std::clamp(maximum, 1, 10000);
  if (!device.is_cuda())
    return {maximum, maximum, false};
  Key key{canonical_key(path), lower(gender), maximum, device.str()};
  if (auto it = probes_.find(key); it != probes_.end())
    return it->second;
  auto fits = [&](int count) {
    clear();
    try {
      {
        SmplxModel model(path, device, gender);
        auto options = at::TensorOptions().dtype(at::kFloat).device(device);
        auto pose = at::zeros({count, 66}, options),
             betas = at::zeros({count, 10}, options),
             translation = at::zeros({count, 3}, options);
        auto out = model.forward(betas, pose, translation);
        at::accelerator::synchronizeDevice(device.index());
      }
      clear();
      return true;
    } catch (const std::exception &e) {
      clear();
      if (!oom(e))
        throw;
      return false;
    }
  };
  BatchProbe result{maximum, maximum, false};
  if (!fits(maximum)) {
    int low = 0, high = maximum;
    while (low + 1 < high) {
      int candidate = (low + high) / 2;
      if (fits(candidate))
        low = candidate;
      else
        high = candidate;
    }
    if (!low)
      throw std::runtime_error("SMPL-X CUDA forward OOM even at batch_size=1.");
    result = {low, maximum, true};
  }
  probes_[key] = result;
  return result;
}
BodyOutput BodyRuntime::motion(const std::filesystem::path &path,
                               const SmplMotion &sequence,
                               const std::vector<int32_t> &frames,
                               const BodyBatchOptions &options) {
  ProfileStage profile("source_motion_with_D2H");
  if (frames.empty())
    throw std::invalid_argument("need at least one array to concatenate");
  auto device = resolve_body_device(options.device);
  int batch = options.batch_size;
  auto &diagnostic = log_ ? *log_ : std::cout;
  bool probe_used = false, probe_limit_oom = false;
  int probe_maximum = 0, probe_tested_limit = 0;
  RuntimeKey runtime{canonical_key(path), lower(sequence.gender), device.str()};
  if (options.requested_batch_size <= 0 && device.is_cuda()) {
    int limit = std::clamp(options.max_batch_size, 1, 10000);
    if (frames.size() <= static_cast<size_t>(options.batch_size))
      limit = std::min<int>(frames.size(), limit);
    auto result = probe(path, sequence.gender, limit, device);
    probe_used = true;
    probe_limit_oom = result.limit_oom;
    probe_maximum = result.maximum;
    probe_tested_limit = result.tested_limit;
    batch = result.limit_oom
                ? std::max(1, int(result.maximum *
                                  std::clamp(options.safety_factor, .05, 1.)))
                : result.maximum;
  } else if (options.requested_batch_size > 0)
    batch = std::min(options.requested_batch_size,
                     std::max(1, options.max_batch_size));
  const int cached_limit = device.is_cuda() && limits_.contains(runtime)
                               ? limits_.at(runtime) : 0;
  if (device.is_cuda() && limits_.contains(runtime))
    batch = std::min(batch, limits_.at(runtime));
  batch = std::max(1, std::min<int>(batch, frames.size()));
  diagnostic << "[SurfaceRetarget][SMPLXBatch] begin device=" << device
             << " frames=" << frames.size() << " requested=" << options.requested_batch_size
             << " max=" << options.max_batch_size << " base=" << options.batch_size
             << " effective_initial=" << batch << " cached_limit=" << cached_limit
             << " probe_used=" << int(probe_used) << " probe_maximum=" << probe_maximum
             << " probe_tested_limit=" << probe_tested_limit
             << " probe_limit_oom=" << int(probe_limit_oom) << "\n";
  std::vector<at::Tensor> vertices, joints;
  size_t start = 0, completed_batches = 0, oom_count = 0;
  int minimum_count = 0, maximum_count = 0;
  while (start < frames.size()) {
    size_t end = std::min(start + batch, frames.size());
    int count = end - start;
    std::shared_ptr<SmplxModel> model;
    BodyOutput output;
    try {
      model = cached(path, sequence.gender, count, device);
      output = smpl_motion_batch(
          *model, sequence, {frames.begin() + start, frames.begin() + end});
    } catch (const std::exception &e) {
      if (!device.is_cuda() || !oom(e) || batch <= 1)
        throw;
      const int previous_batch = batch;
      batch = std::max(1, batch / 2);
      ++oom_count;
      diagnostic << "[SurfaceRetarget][SMPLXBatch] oom frame_start=" << start
                 << " attempted_count=" << count << " previous_batch=" << previous_batch
                 << " next_batch=" << batch << "\n";
      Key key{canonical_key(path), lower(sequence.gender), count, device.str()};
      models_.remove_if([&](const Entry &e) { return e.key == key; });
      model.reset();
      limits_[runtime] = limits_.contains(runtime)
                             ? std::min(limits_.at(runtime), batch)
                             : batch;
      clear();
      continue;
    }
    vertices.push_back(output.vertices);
    joints.push_back(output.joints);
    ++completed_batches;
    minimum_count = minimum_count ? std::min(minimum_count, count) : count;
    maximum_count = std::max(maximum_count, count);
    start = end;
  }
  BodyOutput result{at::cat(vertices, 0), at::cat(joints, 0), {}};
  diagnostic << "[SurfaceRetarget][SMPLXBatch] end batch_count=" << completed_batches
             << " min=" << minimum_count << " max=" << maximum_count
             << " final=" << batch << " oom_count=" << oom_count << "\n";
  return result;
}
} // namespace umr
