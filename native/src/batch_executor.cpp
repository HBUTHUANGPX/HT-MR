#include "umr/batch_executor.hpp"
#include "umr/arguments.hpp"
#include "umr/profile.hpp"
#include "umr/retarget.hpp"
#include <cfenv>
#include <cstdlib>
#include <ostream>
#include <set>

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

static BatchJobResult run_thread_job(const BatchJob &job,
                                    const std::filesystem::path &root,
                                    std::ostream &log, bool progress,
                                    std::function<void()> check_cancelled, bool source) {
  BatchJobResult result{job.id, 0, job.output, {}};
  try {
    FloatingPointEnvironment floating_point_environment;
    ProfileRun profile(&result.profile);
    RetargetHooks hooks;
    hooks.check_cancelled = std::move(check_cancelled);
    if (hooks.check_cancelled)
      hooks.check_cancelled();
    auto args = parse_retarget_workflow_arguments(job.argv, root);
    if (std::getenv("UMR_SOURCE_FEATURE_AUDIT"))
      throw Error("ValueError",
                  "Thread executor requires a unique audit path per task. "
                  "Unset UMR_SOURCE_FEATURE_AUDIT before batching.");
    if (source) {
      if (!args.find("reference_source_cache_output"))
        throw Error("ValueError", "Source thread requires reference source capture");
      // Keep the original source device, body batch size and full-source math.
      args.set("native_batch_source", Value::logical(false));
    } else {
      args.set("native_batch_source", Value::logical(true));
      args.set("smplx_device", Value::string("cpu"));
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
  return run_thread_job(job, root, log, progress, std::move(check_cancelled), false);
}
BatchJobResult run_thread_source_job(const BatchJob &job,
    const std::filesystem::path &root, std::ostream &log,
    std::function<void()> check_cancelled) {
  return run_thread_job(job, root, log, false, std::move(check_cancelled), true);
}
} // namespace umr
