#pragma once
#include "umr/value.hpp"
#include <filesystem>
#include <nlohmann/json.hpp>
namespace htmr::emr::eval::hoi_eval {
using Json = nlohmann::ordered_json;
Json from_value(const umr::Value &);
umr::Value to_value(const Json &);
Json read_json(const std::filesystem::path &);
void write_json(const std::filesystem::path &, const Json &);
Json load_metrics_config(const std::filesystem::path & = {});
Json check_gates(const Json &row, const Json &config);
Json pass_keys(const Json &gates, const Json &config);
Json summarize(const Json &rows, const Json &config);
std::string markdown_table(const Json &summaries, const std::string &title,
                           const Json &config);
std::string per_clip_table(const Json &rows,
                           const std::vector<std::string> &names,
                           const Json &config);
std::string format_metric(const Json &);
} // namespace htmr::emr::eval::hoi_eval
