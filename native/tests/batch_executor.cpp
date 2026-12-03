#include "umr/batch_executor.hpp"
#include <array>
#include <cfenv>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <thread>

namespace {
void require(bool condition, const char *message) {
  if (!condition)
    throw std::runtime_error(message);
}
}

int main() {
  try {
    namespace fs = std::filesystem;
    const auto root = fs::temp_directory_path();
    auto output = root / "umr-batch-executor-output.npz";
    umr::validate_batch_jobs({{1, {}, output}, {2, {}, root / "other.npz"}});
    bool duplicate = false;
    try {
      auto alias = output;
      alias.replace_extension();
      alias = alias.lexically_relative(fs::current_path());
      umr::validate_batch_jobs({{1, {}, output}, {2, {}, alias}});
    } catch (const umr::Error &error) {
      duplicate = error.category == "ValueError";
    }
    require(duplicate, "output aliases must be rejected before task admission");
    duplicate = false;
    try {
      umr::validate_batch_jobs({{1, {}, output}, {1, {}, root / "other.npz"}});
    } catch (const umr::Error &error) {
      duplicate = error.category == "ValueError";
    }
    require(duplicate, "duplicate task IDs must be rejected");

    std::ostringstream cancelled_log;
    const auto cancelled = umr::run_thread_batch_job(
        {9, {"--invalid-batch-test-flag"}, output}, root, cancelled_log, false,
        [] { throw umr::Error("KeyboardInterrupt", "cancelled before parsing"); });
    require(cancelled.id == 9 && cancelled.exit_code != 0 &&
            cancelled_log.str().find("cancelled before parsing") != std::string::npos,
            "cancelled worker must return before parsing the job");

    std::ostringstream source_cancelled_log;
    const auto source_cancelled = umr::run_thread_source_job(
        {10, {"--invalid-batch-test-flag"}, output}, root, source_cancelled_log,
        [] { throw umr::Error("KeyboardInterrupt", "source cancelled before parsing"); });
    require(source_cancelled.id == 10 && source_cancelled.exit_code != 0 &&
            source_cancelled_log.str().find("source cancelled before parsing") != std::string::npos,
            "cancelled source must return before parsing the job");

    setenv("UMR_BATCH_PROFILE", "1", 1);
    std::array<umr::BatchJobResult, 4> results;
    std::array<std::string, 4> logs;
    std::array<int, 4> rounding{};
    std::vector<std::jthread> threads;
    for (size_t i = 0; i < results.size(); ++i)
      threads.emplace_back([&, i] {
        std::fesetround(FE_DOWNWARD);
        std::ostringstream log;
        const umr::BatchJob job{i, {"--invalid-batch-test-flag-" + std::to_string(i)},
                               root / (std::to_string(i) + ".npz")};
        results[i] = i % 2 ? umr::run_thread_source_job(job, root, log)
                           : umr::run_thread_batch_job(job, root, log, false);
        rounding[i] = std::fegetround();
        logs[i] = log.str();
      });
    for (auto &thread : threads)
      thread.join();
    for (size_t i = 0; i < results.size(); ++i) {
      require(results[i].id == i, "failed job must retain its task ID");
      require(results[i].exit_code == 2, "argument failure must produce code 2");
      const auto *status = results[i].profile.find("status");
      require(status && status->text == "failed", "failure profile missing");
      require(rounding[i] == FE_DOWNWARD, "worker did not restore rounding mode");
      require(logs[i].find("--invalid-batch-test-flag-" + std::to_string(i)) !=
                  std::string::npos,
              "job diagnostics missing");
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
