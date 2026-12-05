#include "common.hpp"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>

namespace htmr::emr::setup {
namespace {
struct Options {
  std::string robot, name = "fitted", geometry;
  Path out;
  int tree_distance = 2;
  bool write = false, set_default = false, no_floor = false, dense = false,
       help = false;
  double floor_tol = .0009;
  FitSettings foot, body;
  Options() {
    foot.grid = .005;
    foot.inflate = .005;
    foot.tol = .0015;
    foot.target_frac = 1.;
    foot.max_spheres = 96;
    foot.n_targets = 16000;
    foot.n_check = 40000;
    body.grid = .008;
    body.inflate = .008;
    body.tol = .006;
    body.target_frac = .99;
    body.max_spheres = 16;
    body.n_targets = 8000;
    body.n_check = 20000;
  }
};
double number(const std::string &v) {
  size_t n = 0;
  double x = std::stod(v, &n);
  if (n != v.size() || !std::isfinite(x))
    throw std::invalid_argument("invalid number: " + v);
  return x;
}
int integer(const std::string &v) {
  size_t n = 0;
  int x = std::stoi(v, &n);
  if (n != v.size())
    throw std::invalid_argument("invalid integer: " + v);
  return x;
}
Options parse(int argc, char **argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i], v;
    auto eq = arg.find('=');
    bool attached = eq != std::string::npos;
    if (attached) {
      v = arg.substr(eq + 1);
      arg.resize(eq);
    }
    auto flag = [&](bool &target) {
      if (attached)
        throw std::invalid_argument(arg + " does not take a value");
      target = true;
    };
    if (arg == "--help" || arg == "-h") {
      flag(o.help);
      continue;
    }
    if (arg == "--write-config") {
      flag(o.write);
      continue;
    }
    if (arg == "--set-default") {
      flag(o.set_default);
      continue;
    }
    if (arg == "--no-floor-points") {
      flag(o.no_floor);
      continue;
    }
    if (arg == "--dense-feet") {
      flag(o.dense);
      continue;
    }
    if (!attached) {
      if (i + 1 >= argc || std::string_view(argv[i + 1]).starts_with("--") ||
          std::string_view(argv[i + 1]) == "-h")
        throw std::invalid_argument("missing value for " + arg);
      v = argv[++i];
    }
    if (arg == "--robot")
      o.robot = v;
    else if (arg == "--name")
      o.name = v;
    else if (arg == "--out")
      o.out = v;
    else if (arg == "--geometry") {
      if (v != "collision" && v != "visual_supplement" && v != "evaluation")
        throw std::invalid_argument("invalid geometry: " + v);
      o.geometry = v;
    } else if (arg == "--tree-distance")
      o.tree_distance = integer(v);
    else if (arg == "--floor-point-tol")
      o.floor_tol = number(v);
    else {
      FitSettings *s = nullptr;
      std::string key;
      if (arg.rfind("--foot-", 0) == 0) {
        s = &o.foot;
        key = arg.substr(7);
      }
      if (arg.rfind("--body-", 0) == 0) {
        s = &o.body;
        key = arg.substr(7);
      }
      if (!s)
        throw std::invalid_argument("unrecognized argument: " + arg);
      if (key == "grid")
        s->grid = number(v);
      else if (key == "inflate")
        s->inflate = number(v);
      else if (key == "tol")
        s->tol = number(v);
      else if (key == "target-frac")
        s->target_frac = number(v);
      else if (key == "max-spheres")
        s->max_spheres = integer(v);
      else
        throw std::invalid_argument("unrecognized argument: " + arg);
    }
  }
  if (!o.help && o.robot.empty())
    throw std::invalid_argument("--robot is required");
  return o;
}
Points hull_vertices(const std::vector<Part> &parts) {
  Eigen::Index count = 0;
  for (const auto &p : parts)
    count += std::get<HullPart>(p).vertices.rows();
  Points v(count, 3);
  Eigen::Index offset = 0;
  for (const auto &p : parts) {
    const auto &h = std::get<HullPart>(p).vertices;
    v.middleRows(offset, h.rows()) = h;
    offset += h.rows();
  }
  return v;
}
Points select_points(const Points &v, const std::vector<int> &indices) {
  Points p(indices.size(), 3);
  for (size_t i = 0; i < indices.size(); ++i)
    p.row(i) = v.row(indices[i]);
  return p;
}
Json supplement_links(const Context &c) {
  std::set<std::string> names;
  const auto &m = c.robot->mj_model();
  if (c.geometry != "collision")
    for (int g : c.robot->visual_geoms()) {
      if (m.geom_type[g] != mjGEOM_MESH ||
          !c.robot->evaluation_geoms().count(g))
        continue;
      // A visual mesh already represented by a collision mesh is not a
      // supplement.
      bool represented = false;
      for (int h = 0; h < m.ngeom; ++h)
        if (m.geom_bodyid[h] == m.geom_bodyid[g] &&
            m.geom_type[h] == mjGEOM_MESH &&
            (m.geom_contype[h] || m.geom_conaffinity[h]) &&
            m.geom_dataid[h] == m.geom_dataid[g] && h != g)
          represented = true;
      if (!represented) {
        const char *name = mj_id2name(&m, mjOBJ_BODY, m.geom_bodyid[g]);
        if (name)
          names.insert(name);
      }
    }
  Json out = Json::array();
  for (const auto &name : names)
    out.push_back(name);
  return out;
}
void help() {
  std::cout
      << "Fit collision spheres and self-collision pairs.\n"
         "--robot ROBOT (required) --name fitted --out PATH --tree-distance 2\n"
         "--write-config --set-default --geometry "
         "{collision,visual_supplement,evaluation}\n"
         "--no-floor-points --dense-feet --floor-point-tol 0.0009\n"
         "--foot-grid 0.005 --foot-inflate 0.005 --foot-tol 0.0015\n"
         "--foot-target-frac 1.0 --foot-max-spheres 96\n"
         "--body-grid 0.008 --body-inflate 0.008 --body-tol 0.006\n"
         "--body-target-frac 0.99 --body-max-spheres 16\n";
}
} // namespace

int spheres_main(int argc, char **argv) {
  try {
    const auto o = parse(argc, argv);
    if (o.help) {
      help();
      return 0;
    }
    Context c(o.robot, o.geometry);
    Path out = o.out.empty()
                   ? c.roots.config / "robots" / "collision" / (c.name + ".yml")
                   : o.out;
    if (out.is_relative())
      out = c.roots.package / out;
    Path relative;
    if (o.write) {
      relative = std::filesystem::weakly_canonical(out).lexically_relative(
          std::filesystem::weakly_canonical(c.roots.config));
      if (relative.empty() || relative.is_absolute() ||
          *relative.begin() == "..")
        throw std::invalid_argument(
            "--write-config needs --out under the package config root (" +
            c.roots.config.string() + "); got " + out.string());
    }
    const auto parts = c.parts();
    Json floor = Json::object(), floor_report = Json::object();
    if (!o.no_floor)
      for (int side = 0; side < 2; ++side) {
        const auto &link = c.feet[side];
        auto geoms = c.sole_geoms(side);
        // An empty explicit selection must not turn into Context's all-geoms
        // default.
        if (geoms.empty())
          continue;
        auto sole = c.parts(geoms, {link});
        auto it = sole.find(link);
        if (it == sole.end() || it->second.empty() ||
            !std::all_of(it->second.begin(), it->second.end(),
                         [](const Part &p) {
                           return std::holds_alternative<HullPart>(p);
                         }))
          continue;
        auto v = hull_vertices(it->second);
        auto [idx, rep] = support_points(v, o.floor_tol);
        floor[link] = points_json(select_points(v, idx));
        floor_report[link] = rounded_report(rep);
        std::cout << link << ": " << idx.size() << " floor points of "
                  << rep.at("hull_vertices")
                  << " hull vertices, support error <= "
                  << rep.at("max_error_mm") << " mm\n";
      }
    SphereMap fitted;
    Json report = Json::object(), spheres = Json::object();
    size_t n_sph = 0, n_parts = 0;
    for (const auto &entry : parts)
      n_parts += entry.second.size();
    std::cout << c.name << ": " << n_parts << " collision geoms on "
              << parts.size() << " links\n";
    for (const auto &link : c.links) {
      auto it = parts.find(link);
      if (it == parts.end())
        continue;
      bool foot = std::find(c.feet.begin(), c.feet.end(), link) != c.feet.end();
      std::string group =
          foot && (!floor.contains(link) || o.dense) ? "foot" : "body";
      auto fit = fit_link(it->second, group == "foot" ? o.foot : o.body);
      report[link] = {
          {"group", group},
          {"parts", fit.report.at("parts")},
          {"spheres", fit.report.at("spheres")},
          {"inflation_bound_mm",
           rounded(fit.report.at("inflation_bound_mm").get<double>(), 3)},
          {"coverage", rounded_report(fit.report.at("coverage"))}};
      Json rows = Json::array();
      for (Eigen::Index i = 0; i < fit.radii.size(); ++i)
        rows.push_back({{"center", vector_json(fit.centers.row(i).transpose())},
                        {"radius", rounded(fit.radii[i], 6)}});
      spheres[link] = std::move(rows);
      n_sph += fit.radii.size();
      std::cout << link << " " << group << " " << it->second.size() << " parts "
                << fit.radii.size() << " spheres " << report[link].dump()
                << '\n';
      fitted.emplace(link, std::move(fit));
    }
    auto [kept, dropped] = self_collision_pairs(c, fitted, o.tree_distance);
    size_t sphere_pairs = 0;
    for (const auto &pair : kept)
      sphere_pairs += fitted.at(pair.at(0).get<std::string>()).radii.size() *
                      fitted.at(pair.at(1).get<std::string>()).radii.size();
    std::cout << "spheres: " << n_sph
              << "; self-collision link pairs: " << kept.size() << " kept ("
              << sphere_pairs << " sphere pairs), " << dropped.size()
              << " dropped (overlap at the zero pose): " << dropped.dump()
              << '\n';
    auto model = c.model_path();
    Json meta = {
        {"robot", c.name},
        {"generator", "scripts/setup/fit_collision_spheres.py"},
        {"source_model",
         "assets:" + model.lexically_relative(c.roots.assets).generic_string()},
        {"source_model_sha256", sha256(model)},
        {"source_commit", git_commit(model)},
        {"geometry", c.geometry == "collision"
                         ? "MuJoCo-compiled collision geoms (mesh convex "
                           "hulls) in link frames at qpos0"
                         : "MuJoCo-compiled evaluation geometry (collision "
                           "geoms plus the selected visual meshes; mesh convex "
                           "hulls) in link frames at qpos0"},
        {"evaluation_geometry", c.geometry},
        {"visual_supplement", supplement_links(c)},
        {"foot_geometry", c.foot_geometry},
        {"settings", {{"foot", o.foot.to_json()}, {"body", o.body.to_json()}}},
        {"foot_links", c.feet},
        {"num_spheres", n_sph},
        {"self_collision",
         {{"tree_distance", o.tree_distance},
          {"pairs", kept.size()},
          {"sphere_pairs", sphere_pairs},
          {"dropped_overlap_at_zero_pose", dropped}}},
        {"links", report}};
    if (!floor.empty())
      meta["floor_points"] = {
          {"note", "hull vertices of the feet's evaluation sole geometry that "
                   "bound the foot from below in every orientation to within "
                   "the support error (geometry/sphere_fit.py support_points); "
                   "the floor CBF uses them instead of the foot spheres"},
          {"links", floor_report}};
    Json data = {{"meta", meta}, {"collision_spheres", spheres}};
    if (!floor.empty())
      data["floor_points"] = floor;
    write_yaml(out, data, "scripts/setup/fit_collision_spheres.py");
    std::cout << "wrote " << out.string() << '\n';
    if (o.write) {
      auto raw = c.raw;
      Json sets = raw.value("collision_spheres", Json::object());
      std::string covered = c.geometry == "collision"
                                ? "collision geoms"
                                : "evaluation geometry (" + c.geometry + ")";
      sets[o.name] = {
          {"source", "config:" + relative.generic_string()},
          {"note",
           "fitted to the evaluation model's " + covered +
               " by scripts/setup/fit_collision_spheres.py (" +
               std::to_string(n_sph) +
               " spheres; settings, coverage and provenance in the YAML meta)"},
          {"self_collision",
           {{"note", "link pairs more than " + std::to_string(o.tree_distance) +
                         " joints apart, without the pairs whose spheres "
                         "overlap at the zero pose (" +
                         std::to_string(dropped.size()) +
                         " dropped, listed in the YAML meta)"},
            {"pairs", kept}}}};
      raw["collision_spheres"] = sets;
      if (o.set_default)
        raw["default_spheres"] = o.name;
      write_config(c.config_path, raw);
      std::cout << "updated " << c.config_path.string() << " (" << o.name
                << ": " << kept.size() << " link pairs)\n";
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "fit_collision_spheres: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr::setup
