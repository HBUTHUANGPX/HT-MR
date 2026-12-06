#pragma once
#include <filesystem>
#include <string>
namespace htmr::emr::data {
struct Roots {
  std::filesystem::path repository, data, third_party, raw, datasets,
      body_models, config;
};
Roots roots(const std::filesystem::path &repository = {});
std::string rel(const std::filesystem::path &, const Roots &);
std::string git_commit(const std::filesystem::path &);
} // namespace htmr::emr::data
