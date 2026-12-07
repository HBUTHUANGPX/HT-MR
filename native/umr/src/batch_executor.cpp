#include "umr/batch_executor.hpp"
#include "umr/arguments.hpp"
#include "umr/profile.hpp"
#include "umr/retarget.hpp"
#include <cfenv>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <ostream>
#include <set>
#include <thread>
#include <unistd.h>

namespace umr {
namespace {
class FloatingPointEnvironment {
public:
  FloatingPointEnvironment() {
    if (std::fegetenv(&previous_) || std::fesetenv(FE_DFL_ENV))
      throw Error("RuntimeError", "Cannot initialize worker floating-point environment");
  }
  ~FloatingPointEnvironment() { std::fesetenv(&previous_); }

private:
  std::fenv_t previous_;
};
} // namespace

std::vector<std::vector<size_t>> partition_pipeline_jobs(size_t task_count,
                                                        size_t worker_count) {
  if (!worker_count)
    throw Error("ValueError", "Independent pipeline requires at least one worker");
  std::vector<std::vector<size_t>> assignments(worker_count);
  size_t next = 0;
  for (size_t worker = 0; worker < worker_count; ++worker) {
    const auto count = task_count / worker_count + (worker < task_count % worker_count);
    assignments[worker].reserve(count);
    for (size_t i = 0; i < count; ++i)
      assignments[worker].push_back(next++);
  }
  return assignments;
}

void validate_batch_jobs(const std::vector<BatchJob> &jobs) {
  std::set<size_t> ids;
  std::set<std::filesystem::path> outputs;
  for (const auto &job : jobs) {
    if (!ids.insert(job.id).second)
      throw Error("ValueError", "Duplicate batch task ID " + std::to_string(job.id));
    auto output = job.output;
    if (!output.string().ends_with(".npz"))
      output += ".npz";
    auto canonical =
        std::filesystem::weakly_canonical(std::filesystem::absolute(output));
    if (!outputs.insert(canonical).second)
      throw Error("ValueError", "Batch output collision: " + output.string());
  }
}

enum class JobMode { Consumer, SourceCapture, Pipeline };

static BatchJobResult run_thread_job(const BatchJob &job,
                                    const std::filesystem::path &root,
                                    std::ostream &log, bool progress,
                                    std::function<void()> check_cancelled, JobMode mode) {
  BatchJobResult result{job.id, 0, job.output, {}};
  try {
    FloatingPointEnvironment floating_point_environment;
    ProfileRun profile(&result.profile);
    if (mode == JobMode::Pipeline)
      log << "[PipelineWorker] pid=" << getpid()
          << " thread=" << std::this_thread::get_id()
          << " task=" << job.id << " start" << std::endl;
    RetargetHooks hooks;
    hooks.check_cancelled = std::move(check_cancelled);
    if (hooks.check_cancelled)
      hooks.check_cancelled();
    auto args = parse_retarget_workflow_arguments(job.argv, root);
    if (std::getenv("UMR_SOURCE_FEATURE_AUDIT"))
      throw Error("ValueError",
                  "Thread executor requires a unique audit path per task. "
                  "Unset UMR_SOURCE_FEATURE_AUDIT before batching.");
    if (mode == JobMode::SourceCapture) {
      if (!args.find("reference_source_cache_output"))
        throw Error("ValueError", "Source thread requires reference source capture");
      // Keep the original source device, body batch size and full-source math.
      args.set("native_batch_source", Value::logical(false));
    } else if (mode == JobMode::Consumer) {
      args.set("native_batch_source", Value::logical(true));
      args.set("smplx_device", Value::string("cpu"));
    } else {
      for (const char *key : {"source_feature_cache", "reference_source_cache_output",
                              "prepare_source_cache_only"})
        if (const auto *value = args.find(key); value && value->truth())
          throw Error("ValueError", std::string("Independent pipeline rejects ") + key);
      const auto *configured_device = args.find("smplx_device");
      auto device = configured_device ? configured_device->text : "auto";
      std::transform(device.begin(), device.end(), device.begin(),
                     [](unsigned char c) { return std::tolower(c); });
      if (device != "auto" && device != "cpu" && device != "cuda" && device != "cuda:0")
        throw Error("ValueError", "Independent pipeline source device must be auto, cpu, cuda or cuda:0");
      // retarget_smpl_cached snapshots native_batch_source for atomic result
      // publishing, then reference_full_source selects the original full-source
      // arithmetic and clears the source sampling flag before setup. Both are
      // required: false alone would bypass atomic publication.
      args.set("native_batch_source", Value::logical(true));
      args.set("reference_full_source", Value::logical(true));
    }
    retarget_smpl_cached(std::move(args), root, log, progress, &hooks);
  } catch (const Error &error) {
    log << "[NativeWorker] " << error.what() << std::endl;
    result.exit_code = error.category == "ArgumentError" ? 2 : 1;
  } catch (const std::exception &error) {
    log << "[NativeWorker] " << error.what() << std::endl;
    result.exit_code = 1;
  }
  return result;
}
BatchJobResult run_thread_batch_job(const BatchJob &job,
    const std::filesystem::path &root, std::ostream &log, bool progress,
    std::function<void()> check_cancelled) {
  return run_thread_job(job, root, log, progress, std::move(check_cancelled), JobMode::Consumer);
}
BatchJobResult run_thread_source_job(const BatchJob &job,
    const std::filesystem::path &root, std::ostream &log,
    std::function<void()> check_cancelled) {
  return run_thread_job(job, root, log, false, std::move(check_cancelled), JobMode::SourceCapture);
}
BatchJobResult run_thread_pipeline_job(const BatchJob &job,
    const std::filesystem::path &root, std::ostream &log, bool progress,
    std::function<void()> check_cancelled) {
  return run_thread_job(job, root, log, progress, std::move(check_cancelled), JobMode::Pipeline);
}
} // namespace umr
