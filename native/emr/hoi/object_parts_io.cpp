#include "object_parts_io.hpp"
#include <fstream>
#include <stdexcept>
namespace htmr::emr::hoi {
const umr::Value& hoi_parts_setting(const umr::Value& cfg, const std::string& dataset, bool articulated) {
  const char* key = dataset == "humoto" ? "object_parts_humoto" :
      (dataset == "arctic" || articulated ? "object_parts_arctic" : "object_parts");
  const auto* v = cfg.find(key);
  if (!v) throw std::invalid_argument(std::string("missing parts setting: ") + key);
  return *v;
}
void load_hoi_convex_parts(std::array<HandPairInput, 2>& scenes, const std::filesystem::path& root,
                           const std::string& object, const std::vector<std::string>& names) {
  for (size_t b = 0; b < scenes[0].contact.bodies.size(); ++b) {
    auto folder = root / object;
    if (scenes[0].contact.bodies.size() > 1) folder /= names.at(b);
    std::vector<std::filesystem::path> files;
    std::ifstream f(folder / "collision.json");
    if (f) {
      auto manifest = umr::parse_json(std::string(std::istreambuf_iterator<char>(f), {}));
      auto* geoms = manifest.find("geoms");
      if (!geoms || geoms->kind != umr::Value::Kind::Array) throw std::invalid_argument("convex parts require geoms array");
      for (const auto& g : geoms->items) {
        auto* file = g.find("file");
        if (!file || file->kind != umr::Value::Kind::String || file->text.empty()) throw std::invalid_argument("convex part requires file");
        files.push_back(folder / file->text);
      }
    } else for (const auto* name : {"mesh.stl", "mesh.obj"}) if (std::filesystem::is_regular_file(folder / name)) {
      files.push_back(folder / name); break;
    }
    if (files.empty()) throw std::invalid_argument("no convex parts under " + folder.string());
    std::vector<HandPoints> convex;
    for (const auto& file : files) convex.push_back(load_hand_mesh(file).vertices);
    scenes[0].contact.bodies[b].convex_parts = convex;
    for (auto& part : convex) for (auto& p : part) p.x() = -p.x();
    scenes[1].contact.bodies.at(b).convex_parts = std::move(convex);
  }
}
} // namespace htmr::emr::hoi
