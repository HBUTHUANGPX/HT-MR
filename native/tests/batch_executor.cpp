#include "umr/batch_executor.hpp"
#include <array>
#include <cfenv>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <unistd.h>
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
    for (const auto [count, workers] :
         std::array<std::pair<size_t, size_t>, 4>{{{800, 8}, {803, 8}, {3, 8}, {0, 8}}}) {
      const auto partitions = umr::partition_pipeline_jobs(count, workers);
      require(partitions.size() == workers, "partition must retain requested worker slots");
      size_t next = 0;
      for (size_t worker = 0; worker < workers; ++worker) {
        require(partitions[worker].size() == count / workers + (worker < count % workers),
                "partition sizes must differ by at most one with early remainder");
        for (const auto index : partitions[worker])
          require(index == next++, "partition must be contiguous and exact-once");
      }
      require(next == count, "partition lost a task");
    }
    bool invalid_partition = false;
    try { (void)umr::partition_pipeline_jobs(1, 0); }
    catch (const umr::Error &error) { invalid_partition = error.category == "ValueError"; }
    require(invalid_partition, "zero workers must fail");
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

    std::ostringstream pipeline_cancelled_log;
    const auto pipeline_cancelled = umr::run_thread_pipeline_job(
        {11, {"--invalid-batch-test-flag"}, output}, root, pipeline_cancelled_log, false,
        [] { throw umr::Error("KeyboardInterrupt", "pipeline cancelled before parsing"); });
    require(pipeline_cancelled.id == 11 && pipeline_cancelled.exit_code != 0 &&
            pipeline_cancelled_log.str().find("pipeline cancelled before parsing") != std::string::npos,
            "cancelled pipeline must return before parsing the job");

    const auto config_path = root / ("umr-pipeline-options-" + std::to_string(getpid()) + ".json");
    struct ConfigCleanup {
      fs::path path;
      ~ConfigCleanup() { std::error_code error; fs::remove(path, error); }
    } config_cleanup{config_path};
    const auto write_config = [&](const char *device) {
      std::ofstream config(config_path);
      config << "{\"robot\":{\"name\":\"test\",\"xml\":\"missing.xml\",\"root_body\":\"root\"},"
             << "\"retarget\":{\"smplx_device\":\"" << device << "\"}}";
    };
    write_config("cuda");
    for (const auto &forbidden : std::vector<std::vector<std::string>>{
             {"--source-feature-cache", (root / "unused.npz").string()},
             {"--reference-source-cache-output", (root / "unused.npycache").string()},
             {"--prepare-source-cache-only"}}) {
      auto argv = std::vector<std::string>{"--config", config_path.string()};
      argv.insert(argv.end(), forbidden.begin(), forbidden.end());
      std::ostringstream log;
      const auto result = umr::run_thread_pipeline_job({12, argv, output}, root, log, false);
      require(result.exit_code != 0 && log.str().find("Independent pipeline rejects") != std::string::npos,
              "pipeline must reject cached/capture/preparation-only modes before source execution");
    }
    write_config("cuda:1");
    std::ostringstream ordinal_log;
    const auto ordinal = umr::run_thread_pipeline_job(
        {13, {"--config", config_path.string()}, output}, root, ordinal_log, false);
    require(ordinal.exit_code != 0 && ordinal_log.str().find("source device") != std::string::npos,
            "pipeline must reject unsupported source CUDA ordinal");

    setenv("UMR_BATCH_PROFILE", "1", 1);
    std::array<umr::BatchJobResult, 6> results;
    std::array<std::string, 6> logs;
    std::array<int, 6> rounding{};
    std::vector<std::jthread> threads;
    for (size_t i = 0; i < results.size(); ++i)
      threads.emplace_back([&, i] {
        std::fesetround(FE_DOWNWARD);
        std::ostringstream log;
        const umr::BatchJob job{i, {"--invalid-batch-test-flag-" + std::to_string(i)},
                               root / (std::to_string(i) + ".npz")};
        results[i] = i % 3 == 0 ? umr::run_thread_pipeline_job(job, root, log, false)
                     : i % 3 == 1 ? umr::run_thread_source_job(job, root, log)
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
