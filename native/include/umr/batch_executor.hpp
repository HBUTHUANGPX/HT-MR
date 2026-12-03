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

// Contiguous count-balanced indices, including empty slots when workers exceed jobs.
// Zero workers is invalid even for an empty manifest.
std::vector<std::vector<size_t>> partition_pipeline_jobs(size_t task_count,
                                                        size_t worker_count);
// Complete original source-to-result path; preserves the configured source device.
BatchJobResult run_thread_pipeline_job(const BatchJob &job,
                                      const std::filesystem::path &root,
                                      std::ostream &log, bool progress,
                                      std::function<void()> check_cancelled = {});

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
