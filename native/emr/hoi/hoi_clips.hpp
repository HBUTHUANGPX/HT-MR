#pragma once
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace htmr::emr::hoi {
struct ClipEntry {
  std::string dataset, sequence;
  std::vector<std::string> tags;
  std::optional<std::pair<int64_t, int64_t>> window;
  std::string id() const;
  std::string name() const;
};
ClipEntry parse_clip_id(std::string text, std::vector<std::string> tags = {});
std::filesystem::path clip_list_path(const std::string&, const std::filesystem::path& config_root = {});
std::vector<ClipEntry> read_clip_entries(const std::string&, const std::filesystem::path& config_root = {});
std::map<std::string, std::vector<std::string>> read_groups(const std::string&, const std::filesystem::path& config_root = {});
std::vector<ClipEntry> expand(const std::vector<std::string>&, const std::filesystem::path& config_root = {});
} // namespace htmr::emr::hoi
