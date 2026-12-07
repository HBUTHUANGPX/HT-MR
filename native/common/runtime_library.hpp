#pragma once
#include <filesystem>
#include <string>
namespace htmr::runtime {
// Resolve a manifest identity relative to the executable. Optional overrides
// change location only: the bytes must still match the executable's pinned SHA.
std::filesystem::path library(const std::string& identity, const char* environment = nullptr);
void verify(const std::string& identity, const std::filesystem::path& path);
void verify_all();
bool configured(const std::string& identity);
void verify_loaded(const std::string& identity);
void verify_prefix(const std::string& prefix);
void verify_prefix_at(const std::string& prefix, const std::filesystem::path& directory);
}  // namespace htmr::runtime
