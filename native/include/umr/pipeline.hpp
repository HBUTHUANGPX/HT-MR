#pragma once
#include "umr/config.hpp"
namespace umr {
Value load_pipeline_config(const std::filesystem::path &,
                           const std::filesystem::path &,
                           const Value &defaults);
bool pipeline_cache_compatible(const std::filesystem::path &, const Value &,
                               const std::filesystem::path &, bool slots);
bool pipeline_result_compatible(const std::filesystem::path &, const Value &,
                                const std::filesystem::path &);
void execute_pipeline(const Value &, const std::filesystem::path &);
Value describe_pipeline(const Value &, const std::filesystem::path &,
                        bool include_retarget = true);
void run_pipeline(const Value &, const Value &, const std::filesystem::path &);
Value parse_pipeline_arguments(const std::vector<std::string> &,
                               bool adapt = false);
} // namespace umr
