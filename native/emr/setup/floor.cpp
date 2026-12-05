#include "common.hpp"
#include <algorithm>
#include <iostream>
#include <set>
#include <stdexcept>

namespace htmr::emr::setup {
int floor_main(int argc, char **argv) {
  try {
    std::string robot;
    Path out;
    double tol = .0009;
    bool help = false;
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i], value;
      auto eq = arg.find('=');
      bool attached = eq != std::string::npos;
      if (attached) {
        value = arg.substr(eq + 1);
        arg.resize(eq);
      }
      if (arg == "--help" || arg == "-h") {
        if (attached)
          throw std::invalid_argument(arg + " does not take a value");
        help = true;
        continue;
      }
      if (arg != "--robot" && arg != "--out" && arg != "--tol")
        throw std::invalid_argument("unrecognized argument: " + arg);
      if (!attached) {
        if (i + 1 >= argc || std::string_view(argv[i + 1]).starts_with("--") ||
            std::string_view(argv[i + 1]) == "-h")
          throw std::invalid_argument("missing value for " + arg);
        value = argv[++i];
      }
      if (arg == "--robot")
        robot = value;
      else if (arg == "--out")
        out = value;
      else {
        size_t n = 0;
        tol = std::stod(value, &n);
        if (n != value.size() || !std::isfinite(tol))
          throw std::invalid_argument("invalid number: " + value);
      }
    }
    if (help) {
      std::cout << "Floor support points for every robot link other than the "
                   "feet.\n--robot ROBOT (required) --tol 0.0009 --out PATH\n";
      return 0;
    }
    if (robot.empty())
      throw std::invalid_argument("--robot is required");
    Context c(robot);
    if (out.empty())
      out = c.roots.config / "robots" / "collision" /
            (c.name + "_floor_points.yml");
    if (out.is_relative())
      out = c.roots.package / out;
    std::set<int> ids = c.robot->evaluation_geoms();
    ids.insert(c.robot->visual_geoms().begin(), c.robot->visual_geoms().end());
    // Empty Context::parts selection means all collision geoms, not no
    // geometry.
    std::map<std::string, std::vector<Part>> parts;
    if (!ids.empty())
      parts = c.parts(std::vector<int>(ids.begin(), ids.end()));
    Json points = Json::object(), report = Json::object();
    size_t total = 0;
    for (const auto &link : c.links) {
      auto it = parts.find(link);
      if (it == parts.end() ||
          std::find(c.feet.begin(), c.feet.end(), link) != c.feet.end())
        continue;
      std::vector<Points> vertices;
      Eigen::Index count = 0;
      for (const auto &part : it->second) {
        vertices.push_back(part_vertices(part, 2000));
        count += vertices.back().rows();
      }
      if (!count)
        continue;
      Points verts(count, 3);
      Eigen::Index offset = 0;
      for (const auto &v : vertices) {
        verts.middleRows(offset, v.rows()) = v;
        offset += v.rows();
      }
      auto [idx, rep] = support_points(verts, tol);
      Points selected(idx.size(), 3);
      for (size_t i = 0; i < idx.size(); ++i)
        selected.row(i) = verts.row(idx[i]);
      points[link] = points_json(selected);
      report[link] = {{"parts", it->second.size()}};
      report[link].update(rounded_report(rep));
      total += idx.size();
      std::cout << link << " " << it->second.size() << " parts "
                << rep.at("hull_vertices") << " hull vertices -> " << idx.size()
                << " points, support error <= " << rep.at("max_error_mm")
                << " mm\n";
    }
    auto model = c.model_path();
    Json data = {
        {"meta",
         {{"robot", c.name},
          {"generator", "scripts/setup/fit_floor_points.py"},
          {"source_model",
           "assets:" +
               model.lexically_relative(c.roots.assets).generic_string()},
          {"source_model_sha256", sha256(model)},
          {"geometry",
           "render geometry: the evaluation geometry plus every visual mesh of "
           "the link (MuJoCo-compiled, mesh convex hulls, spheres sampled on "
           "their surface), in link frames at qpos0"},
          {"excluded",
           {{"feet", c.feet},
            {"note", "the feet have the floor points of the sphere set "
                     "(fit_collision_spheres.py)"}}},
          {"tol_mm", 1000. * tol},
          {"num_points", total},
          {"links", report}}},
        {"floor_points", points}};
    write_yaml(out, data, "scripts/setup/fit_floor_points.py");
    std::cout << "wrote " << out.string() << " (" << total << " points on "
              << points.size() << " links)\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "fit_floor_points: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr::setup
