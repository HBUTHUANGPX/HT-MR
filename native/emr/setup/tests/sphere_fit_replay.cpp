#include "common.hpp"
#include <fstream>
#include <iostream>
using namespace htmr::emr::geometry;
int main(int argc, char **argv) {
  try {
    if (argc == 4 && std::string(argv[1]) == "--robot") {
      htmr::emr::setup::Context c(argv[2]);
      auto parts = c.parts();
      Json out = Json::array();
      for (auto &p : parts.at(argv[3])) {
        if (auto h = std::get_if<HullPart>(&p)) {
          Json v = Json::array();
          for (int i = 0; i < h->vertices.rows(); ++i)
            v.push_back(
                {h->vertices(i, 0), h->vertices(i, 1), h->vertices(i, 2)});
          out.push_back({{"kind", "hull"}, {"vertices", v}});
        }
      }
      std::cout << Json({{"parts", out}}).dump() << '\n';
      return 0;
    }
    if (argc != 2)
      return 2;
    std::ifstream f(argv[1]);
    Json j;
    f >> j;
    std::vector<Part> parts;
    for (auto &p : j.at("parts")) {
      auto vec = [](const Json &x) {
        return Vec3(x[0].get<double>(), x[1].get<double>(), x[2].get<double>());
      };
      std::string kind = p.at("kind");
      if (kind == "sphere")
        parts.push_back(SpherePart{vec(p.at("center")), p.at("radius")});
      else if (kind == "capsule")
        parts.push_back(
            CapsulePart{vec(p.at("p0")), vec(p.at("p1")), p.at("radius")});
      else {
        Points v(p.at("vertices").size(), 3);
        for (int i = 0; i < v.rows(); ++i)
          v.row(i) = vec(p.at("vertices")[i]);
        parts.push_back(HullPart{v});
      }
    }
    auto fit = fit_link(
        parts, FitSettings::from_json(j.value("settings", Json::object())));
    auto points = [](const Points &p) {
      Json out = Json::array();
      for (int i = 0; i < p.rows(); ++i)
        out.push_back({p(i, 0), p(i, 1), p(i, 2)});
      return out;
    };
    Json out = {
        {"centers", points(fit.centers)},
        {"radii", std::vector<double>(fit.radii.data(),
                                      fit.radii.data() + fit.radii.size())},
        {"kinds", fit.kinds},
        {"report", fit.report}};
    if (std::holds_alternative<HullPart>(parts[0])) {
      auto &v = std::get<HullPart>(parts[0]).vertices;
      auto h = convex_hull(v);
      out["faces"] = Json::array();
      for (auto face : h.faces)
        out["faces"].push_back({face[0], face[1], face[2]});
      umr::Pcg64 rng(0);
      out["samples"] = points(hull_surface_samples(v, 12, rng));
      auto [idx, rep] = support_points(v, .0009, 50000, 400000);
      out["support"] = {{"indices", idx}, {"report", rep}};
    }
    std::cout << out.dump() << '\n';
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
