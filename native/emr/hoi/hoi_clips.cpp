#include "hoi_clips.hpp"
#include "emr/config/registry.hpp"
#include "umr/value.hpp"
#include <algorithm>
#include <fstream>
#include <set>
#include <stdexcept>

namespace htmr::emr::hoi {
namespace {
using V = umr::Value;
void validate_dataset(const std::string& s) {
  if (s != "grab" && s != "arctic" && s != "humoto")
    throw std::invalid_argument("unknown HOI dataset: " + s);
}
int64_t integer(const std::string& text) {
  size_t n = 0;
  auto value = std::stoll(text, &n);
  if (n != text.size()) throw std::invalid_argument("invalid clip window: " + text);
  return value;
}
const V& required(const V& v, const char* key) {
  auto* p = v.find(key);
  if (!p) throw std::invalid_argument(std::string("clip list missing ") + key);
  return *p;
}
std::string string(const V& v) {
  return v.kind == V::Kind::String ? v.text : v.json();
}
V read(const std::string& name, const std::filesystem::path& config) {
  const auto path = clip_list_path(name, config);
  std::ifstream f(path);
  if (!f) throw std::invalid_argument("cannot read clip list: " + path.string());
  return umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
}
} // namespace

std::string ClipEntry::id() const {
  return dataset + ":" + sequence + (window ? "@" + std::to_string(window->first) + "-" + std::to_string(window->second) : "");
}
std::string ClipEntry::name() const {
  validate_dataset(dataset);
  auto name = sequence;
  if (dataset == "grab" && name.ends_with(".npz")) name.resize(name.size() - 4);
  std::replace(name.begin(), name.end(), '/', '_');
  return (dataset == "grab" ? "" : dataset + "_") + name;
}
ClipEntry parse_clip_id(std::string text, std::vector<std::string> tags) {
  ClipEntry e; e.tags = std::move(tags);
  if (text.ends_with(".npz")) text.resize(text.size() - 4);
  if (auto at = text.find('@'); at != std::string::npos) {
    auto w = text.substr(at + 1); text.resize(at);
    auto dash = w.find('-');
    if (dash == std::string::npos) throw std::invalid_argument("clip window requires start-stop");
    e.window = {integer(w.substr(0, dash)), integer(w.substr(dash + 1))};
  }
  if (auto colon = text.find(':'); colon != std::string::npos) {
    e.dataset = text.substr(0, colon); e.sequence = text.substr(colon + 1);
  } else if (text.starts_with("humoto_")) {
    e.dataset = "humoto"; e.sequence = text.substr(7);
  } else {
    e.dataset = text.starts_with("arctic_") ? "arctic" : "grab";
    e.sequence = e.dataset == "arctic" ? text.substr(7) : text;
    if (e.dataset == "arctic" || e.sequence.find('/') == std::string::npos)
      if (auto pos = e.sequence.find('_'); pos != std::string::npos) e.sequence[pos] = '/';
  }
  validate_dataset(e.dataset);
  return e;
}
std::filesystem::path clip_list_path(const std::string& name, const std::filesystem::path& config) {
  std::filesystem::path path(name);
  if (path.extension() != ".json") path = "datasets/" + name + ".json";
  return path.is_absolute() || std::filesystem::exists(path) ? path : (config.empty() ? emr_roots().config : config) / path;
}
std::vector<ClipEntry> read_clip_entries(const std::string& name, const std::filesystem::path& config) {
  auto data = read(name, config);
  std::vector<ClipEntry> out;
  if (auto* clips = data.find("clips")) {
    if (clips->kind != V::Kind::Array) throw std::invalid_argument("clips must be an array");
    for (const auto& c : clips->items) {
      ClipEntry e{string(required(c, "dataset")), string(required(c, "sequence")), {}, {}};
      if (auto* tags = c.find("tags")) for (const auto& tag : tags->items) e.tags.push_back(string(tag));
      if (auto* w = c.find("window"); w && w->kind != V::Kind::Null) {
        if (w->items.size() != 2) throw std::invalid_argument("clip window requires two indices");
        e.window = {integer(string(w->items[0])), integer(string(w->items[1]))};
      }
      out.push_back(std::move(e));
    }
  } else {
    auto ds = data.find("dataset") ? string(*data.find("dataset")) : "grab";
    auto tags = ds == "grab" ? std::vector<std::string>{"rigid"} : std::vector<std::string>{};
    for (const auto& seq : required(data, "sequences").items) out.push_back({ds, string(seq), tags, {}});
  }
  return out;
}
std::map<std::string, std::vector<std::string>> read_groups(const std::string& name, const std::filesystem::path& config) {
  auto data = read(name, config);
  auto ds = data.find("dataset") ? string(*data.find("dataset")) : "grab";
  std::map<std::string, std::vector<std::string>> out;
  if (auto* groups = data.find("groups")) for (const auto& [group, items] : groups->entries) {
    auto& names = out[group];
    for (const auto& item : items.items) {
      auto text = string(item);
      names.push_back(parse_clip_id(text.find(':') != std::string::npos || ds == "grab" ? text : ds + ":" + text).name());
    }
  }
  return out;
}
std::vector<ClipEntry> expand(const std::vector<std::string>& items, const std::filesystem::path& config) {
  std::vector<ClipEntry> out;
  std::set<std::string> seen;
  for (const auto& item : items) {
    auto entries = item.ends_with(".json") || std::filesystem::is_regular_file(clip_list_path(item, config))
        ? read_clip_entries(item, config) : std::vector<ClipEntry>{parse_clip_id(item)};
    for (auto& e : entries) if (seen.insert(e.name()).second) out.push_back(std::move(e));
  }
  return out;
}
} // namespace htmr::emr::hoi
