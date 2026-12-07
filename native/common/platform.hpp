#pragma once

#include <filesystem>
#include <initializer_list>
#include <string_view>

namespace htmr::common {

// Returns the canonical path of the running executable, or an empty path on failure.
std::filesystem::path executable_path_or_empty() noexcept;

// Returns the canonical path of the running executable, throwing std::runtime_error on failure.
std::filesystem::path executable_path();

// Returns the first non-empty environment variable value from `keys`, or nullptr if none is set.
const char* first_non_empty_env(std::initializer_list<const char*> keys) noexcept;

// Resolves a directory/file override from the first non-empty environment variable in `keys`.
// Relative paths are resolved against `package_root`; returns `fallback` if none is set.
std::filesystem::path resolve_env_path(std::initializer_list<const char*> keys,
                                       const std::filesystem::path& fallback,
                                       const std::filesystem::path& package_root);

}  // namespace htmr::common
