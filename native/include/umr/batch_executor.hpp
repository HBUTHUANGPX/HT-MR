#pragma once

#include "umr/value.hpp"
#include <filesystem>
#include <functional>
#include <iosfwd>
#include <string>
#include <vector>

namespace umr {
enum class BatchExecutorKind { Process, Thread };

struct BatchJob {
  size_t id;
  std::vector<std::string> argv;
  std::filesystem::path output;
};

struct BatchJobResult {
  size_t id;
  int exit_code = 0;
  std::filesystem::path output;
  Value profile;
};

void validate_batch_jobs(const std::vector<BatchJob> &jobs);
BatchJobResult run_thread_batch_job(const BatchJob &job,
                                    const std::filesystem::path &root,
                                    std::ostream &log, bool progress,
                                    std::function<void()> check_cancelled = {});
// Exact full-source capture; unlike consumer workers, preserves source device.
BatchJobResult run_thread_source_job(const BatchJob &job,
                                    const std::filesystem::path &root,
                                    std::ostream &log,
                                    std::function<void()> check_cancelled = {});
} // namespace umr
