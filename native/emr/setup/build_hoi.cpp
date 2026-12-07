#include "emr/hoi/robot_composition.hpp"
#include "common.hpp"
#include <algorithm>
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <cmath>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace htmr::emr::setup {
namespace {
std::string body_name(const mjModel &m, int b) {
  const char *name = mj_id2name(&m, mjOBJ_BODY, b);
  return name ? name : "";
}
// Python round uses ties-to-even, including for the number of slabs per group.
int slab_group_size(double group, double slab) {
  if (!std::isfinite(group) || !std::isfinite(slab) || slab <= 0)
    throw std::invalid_argument("invalid palm slab grouping distance");
  double x = group / slab, lo = std::floor(x), f = x - lo;
  double n = f < .5   ? lo
             : f > .5 ? lo + 1
                      : (std::fmod(lo, 2) == 0 ? lo : lo + 1);
  if (n > 2147483647.)
    throw std::invalid_argument("palm slab group too large");
  return n < 1 ? 1 : static_cast<int>(n);
}
std::vector<Part> merge_slabs(const std::vector<Part> &parts, const Vec3 &axis,
                              int k) {
  std::vector<Part> result;
  std::vector<HullPart> hulls;
  for (const auto &p : parts) {
    if (auto h = std::get_if<HullPart>(&p))
      hulls.push_back(*h);
    else
      result.push_back(p);
  }
  std::stable_sort(hulls.begin(), hulls.end(),
                   [&](const auto &a, const auto &b) {
                     return a.vertices.colwise().mean().dot(axis) <
                            b.vertices.colwise().mean().dot(axis);
                   });
  for (size_t i = 0; i < hulls.size(); i += k) {
    size_t end = std::min(hulls.size(), i + static_cast<size_t>(k));
    Eigen::Index rows = 0;
    for (size_t j = i; j < end; ++j)
      rows += hulls[j].vertices.rows();
    Points vertices(rows, 3);
    Eigen::Index off = 0;
    for (size_t j = i; j < end; ++j) {
      vertices.middleRows(off, hulls[j].vertices.rows()) = hulls[j].vertices;
      off += hulls[j].vertices.rows();
    }
    result.push_back(HullPart{std::move(vertices)});
  }
  return result;
}
// HumanoidConfig accepts either a source string or a named set object.
std::string sphere_source(const Json &set) {
  if (set.is_string())
    return set.get<std::string>();
  return set.at("source").get<std::string>();
}
Json sphere_pairs(const Json &raw, const Json &set) {
  // The presence of self_collision overrides the legacy list, even when empty.
  const Json own = (set.is_object() && set.contains("self_collision"))
                       ? set.at("self_collision")
                       : raw.value("self_collision", Json::object());
  auto mirror = [](std::string link) {
    if (link.rfind("left_", 0) == 0)
      return std::string("right_") + link.substr(5);
    if (link.rfind("right_", 0) == 0)
      return std::string("left_") + link.substr(6);
    return link;
  };
  Json result = Json::array();
  std::set<std::pair<std::string, std::string>> seen;
  for (const auto &pair : own.value("pairs", Json::array())) {
    std::string a = pair.at(0).get<std::string>(),
                b = pair.at(1).get<std::string>();
    for (int variant = 0; variant < (own.value("mirror", false) ? 2 : 1);
         ++variant) {
      auto x = variant ? mirror(a) : a, y = variant ? mirror(b) : b;
      if (y < x)
        std::swap(x, y);
      if (seen.emplace(x, y).second)
        result.push_back({x, y});
    }
  }
  return result;
}
Json fit_report(const LinkSpheres &fit) {
  Json cov = fit.report.at("coverage");
  for (auto &v : cov.items())
    if (v.value().is_number_float())
      v.value() = rounded(v.value().get<double>(), 4);
  return Json{{"parts", fit.report.at("parts")},
              {"spheres", fit.report.at("spheres")},
              {"inflation_bound_mm",
               rounded(fit.report.at("inflation_bound_mm").get<double>(), 3)},
              {"coverage", cov}};
}
void append(LinkSpheres &dst, const LinkSpheres &src) {
  auto n = dst.radii.size(), count = src.radii.size();
  dst.centers.conservativeResize(n + count, 3);
  dst.centers.bottomRows(count) = src.centers;
  dst.radii.conservativeResize(n + count);
  dst.radii.tail(count) = src.radii;
}
} // namespace

int build_hoi_main(int argc, char **argv) {
  try {
    std::string robot = "unitree_g1_sharpa_wave";
    int distance = 2, palm_max = 48;
    double group = .025;
    bool write = false;
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i], attached;
      auto eq = arg.find('=');
      bool has_value = eq != std::string::npos;
      if (has_value) {
        attached = arg.substr(eq + 1);
        arg.resize(eq);
      }
      auto value = [&]() {
        if (has_value)
          return attached;
        if (i + 1 >= argc || std::string_view(argv[i + 1]).starts_with("--") ||
            std::string_view(argv[i + 1]) == "-h")
          throw std::invalid_argument("missing value for " + arg);
        return std::string(argv[++i]);
      };
      auto integer = [&]() {
        auto v = value();
        size_t n = 0;
        int x = std::stoi(v, &n);
        if (n != v.size())
          throw std::invalid_argument("invalid integer: " + v);
        return x;
      };
      auto number = [&]() {
        auto v = value();
        size_t n = 0;
        double x = std::stod(v, &n);
        if (n != v.size() || !std::isfinite(x))
          throw std::invalid_argument("invalid number: " + v);
        return x;
      };
      if (arg == "--robot")
        robot = value();
      else if (arg == "--tree-distance")
        distance = integer();
      else if (arg == "--palm-slab-group-m")
        group = number();
      else if (arg == "--palm-max-spheres")
        palm_max = integer();
      else if (arg == "--write-config") {
        if (has_value)
          throw std::invalid_argument(arg + " does not take a value");
        write = true;
      } else if (arg == "--help" || arg == "-h") {
        if (has_value)
          throw std::invalid_argument(arg + " does not take a value");
        std::cout << "build-hoi [--robot unitree_g1_sharpa_wave] "
                     "[--tree-distance 2] [--palm-slab-group-m 0.025] "
                     "[--palm-max-spheres 48] [--write-config]\n";
        return 0;
      } else
        throw std::invalid_argument("unknown build-hoi argument: " + arg);
    }
    // Context resolves the caller's config root. Writes deliberately retain the
    // Python semantics: erase the HOI's own set even when --write-config was
    // not requested.
    Context initial(robot);
    Json raw = initial.raw;
    raw.erase("collision_spheres");
    raw.erase("default_spheres");
    write_config(initial.config_path, raw);
    initial.robot.reset();
    Context ctx(robot, "evaluation");
    auto composed = hoi::compose_hoi_robot(ctx.config_path, ctx.roots.config,
                                           ctx.roots.assets);
    Context body(
        (ctx.roots.config / "robots" / (composed.body_name + ".json")).string(),
        "evaluation");
    const auto &sets = body.raw.at("collision_spheres");
    std::string set_name = body.raw.at("default_spheres").get<std::string>();
    const auto &set = sets.at(set_name);
    std::string source = sphere_source(set);
    Path source_path;
    if (source.rfind("config:", 0) == 0)
      source_path = resolve_emr_config(ctx.roots, source.substr(7));
    else if (source.rfind("assets:", 0) == 0)
      source_path = ctx.roots.assets / source.substr(7);
    else
      throw std::invalid_argument(
          "build_hoi body sphere source must use config: or assets: (frax: "
          "resolver is unavailable): " +
          source);
    Json body_yaml = read_yaml(source_path), pairs = Json::array();
    pairs = sphere_pairs(body.raw, set);
    size_t body_pair_count = pairs.size();
    SphereMap spheres;
    std::set<std::string> body_links;
    for (auto &item : body_yaml.at("collision_spheres").items()) {
      LinkSpheres s;
      auto n = item.value().size();
      s.centers.resize(n, 3);
      s.radii.resize(n);
      for (size_t i = 0; i < n; ++i) {
        for (int j = 0; j < 3; ++j)
          s.centers(i, j) = item.value()[i].at("center")[j].get<double>();
        s.radii[i] = item.value()[i].at("radius").get<double>();
      }
      spheres[item.key()] = std::move(s);
      body_links.insert(item.key());
    }
    // Use the composed URDF to include fixed links as well as moving finger
    // links.
    boost::property_tree::ptree xml;
    std::istringstream stream(composed.urdf);
    boost::property_tree::read_xml(stream, xml);
    std::array<std::set<std::string>, 2> hand;
    for (int side = 0; side < 2; ++side) {
      hand[side].insert(composed.palm_links[side]);
      bool changed = true;
      while (changed) {
        changed = false;
        for (const auto &node : xml.get_child("robot"))
          if (node.first == "joint") {
            const auto &j = node.second;
            if (hand[side].count(j.get<std::string>("parent.<xmlattr>.link")))
              changed |= hand[side]
                             .insert(j.get<std::string>("child.<xmlattr>.link"))
                             .second;
          }
      }
    }
    const auto &m = ctx.robot->mj_model();
    std::array<std::vector<int>, 2> hand_geoms;
    std::vector<int> body_geoms;
    for (int g : ctx.robot->evaluation_geoms()) {
      auto name = body_name(m, m.geom_bodyid[g]);
      if (hand[0].count(name))
        hand_geoms[0].push_back(g);
      else if (hand[1].count(name))
        hand_geoms[1].push_back(g);
      else
        body_geoms.push_back(g);
    }
    std::vector<std::string> stock;
    std::set<std::string> removed;
    for (const auto &v : raw.value("remove_body_meshes", Json::array()))
      removed.insert(v.get<std::string>());
    const auto &bm = body.robot->mj_model();
    std::set<std::string> body_names(body.links.begin(), body.links.end());
    for (int g : body.robot->evaluation_geoms()) {
      if (bm.geom_dataid[g] < 0)
        continue;
      const char *mesh = mj_id2name(&bm, mjOBJ_MESH, bm.geom_dataid[g]);
      if (!mesh || !removed.count(mesh))
        continue;
      int b = bm.geom_bodyid[g];
      while (b && !body_names.count(body_name(bm, b)))
        b = bm.body_parentid[b];
      auto name = body_name(bm, b);
      if (!body_names.count(name))
        throw std::runtime_error("stock mesh has no configured link");
      if (std::find(stock.begin(), stock.end(), name) == stock.end())
        stock.push_back(name);
    }
    Json refit = Json::object(), report = Json::object();
    if (!stock.empty()) {
      auto settings = FitSettings::from_json(
          body_yaml.at("meta").at("settings").at("body"));
      if (body_geoms.empty())
        throw std::runtime_error(
            "stock-hand refit has no body evaluation geometry");
      auto parts = ctx.parts(body_geoms);
      for (const auto &link : stock) {
        auto fit = fit_link(parts.at(link), settings);
        Json r = {{"reason", "the body set covers the removed stock hand"},
                  {"settings", "the body set's (meta.settings.body)"}};
        r.update(fit_report(fit));
        refit[link] = r;
        spheres[link] = std::move(fit);
      }
    }
    FitSettings hs;
    hs.grid = .003;
    hs.inflate = .002;
    hs.tol = .0015;
    hs.target_frac = .99;
    hs.max_spheres = 16;
    hs.n_targets = 4000;
    hs.min_radius = .003;
    hs.n_check = 8000;
    FitSettings ps = hs;
    ps.grid = .004;
    ps.tol = .002;
    ps.max_spheres = palm_max;
    ps.n_targets = 8000;
    ps.min_radius = .004;
    ps.n_check = 16000;
    std::map<std::string, int> hand_side;
    // Python SIDES is right, left; collision_parts inserts links in geom order.
    for (int side = 0; side < 2; ++side) {
      if (hand_geoms[side].empty())
        continue; // an empty geom selection means all geoms in Context::parts
      auto parts = ctx.parts(hand_geoms[side]);
      std::vector<std::string> part_order;
      std::set<std::string> configured(ctx.links.begin(), ctx.links.end());
      for (int g : hand_geoms[side]) {
        int b = m.geom_bodyid[g];
        while (b && !configured.count(body_name(m, b)))
          b = m.body_parentid[b];
        auto link = body_name(m, b);
        if (std::find(part_order.begin(), part_order.end(), link) ==
            part_order.end())
          part_order.push_back(link);
      }
      for (const auto &link : part_order) {
        auto it = parts.find(link);
        if (it == parts.end())
          continue;
        auto pp = it->second;
        bool palm = link == composed.mount_parents[side];
        if (palm) {
          auto hc = raw.value("hand_collision", Json::object())
                        .value("convex_slabs", Json::object());
          // Slab settings are keyed by the original (right) hand palm link.
          if (hc.contains(composed.palm_links[0]) &&
              !hc.at(composed.palm_links[0]).empty()) {
            const auto &slab = hc.at(composed.palm_links[0]);
            auto axis = slab.value("axis", std::string("y"));
            auto idx = std::string("xyz").find(axis);
            if (axis.size() != 1 || idx == std::string::npos)
              throw std::invalid_argument("invalid palm slab axis");
            Vec3 direction =
                composed.mounts[side].topLeftCorner<3, 3>().col(idx);
            pp =
                merge_slabs(pp, direction,
                            slab_group_size(group, slab.value("slab_m", .005)));
          }
        }
        auto fit = fit_link(pp, palm ? ps : hs);
        Json r = {{"group", palm ? "palm" : "hand"},
                  {"side", side ? "left" : "right"}};
        r.update(fit_report(fit));
        report[link] = r;
        if (spheres.count(link))
          append(spheres.at(link), fit);
        else
          spheres[link] = std::move(fit);
        hand_side[link] = side;
        std::cout << (side ? "left  " : "right ") << link << " "
                  << r.at("spheres") << " spheres\n";
      }
    }
    ctx.zero();
    const auto &d = ctx.robot->mj_data();
    SphereMap world;
    std::vector<std::string> links;
    for (const auto &link : ctx.links)
      if (spheres.count(link)) {
        links.push_back(link);
        auto s = spheres.at(link);
        int b = ctx.body(link);
        Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> rotation(
            d.xmat + 9 * b);
        s.centers = (s.centers * rotation.transpose()).rowwise() +
                    Eigen::Map<const Vec3>(d.xpos + 3 * b).transpose();
        world[link] = std::move(s);
      }
    std::set<std::string> hand_only;
    for (const auto &[link, side] : hand_side)
      if (!body_links.count(link))
        hand_only.insert(link);
    std::set<std::pair<std::string, std::string>> have;
    for (const auto &p : pairs) {
      std::string a = p[0], b = p[1];
      have.insert(std::minmax(a, b));
    }
    Json dropped = Json::array();
    size_t kept = 0;
    for (size_t i = 0; i < links.size(); ++i)
      for (size_t j = i + 1; j < links.size(); ++j) {
        const auto &a = links[i];
        const auto &b = links[j];
        if (!hand_only.count(a) && !hand_only.count(b))
          continue;
        if (hand_only.count(a) && hand_only.count(b) &&
            hand_side.at(a) == hand_side.at(b))
          continue;
        if (ctx.tree_distance(ctx.body(a), ctx.body(b)) <= distance ||
            have.count(std::minmax(a, b)))
          continue;
        const auto &x = world.at(a);
        const auto &y = world.at(b);
        if (spheres_overlap(x.centers, x.radii, y.centers, y.radii) < 0)
          dropped.push_back({a, b});
        else {
          pairs.push_back({a, b});
          ++kept;
        }
      }
    size_t total = 0, nhand = 0, sphere_pairs = 0;
    for (const auto &[link, s] : spheres)
      total += s.radii.size();
    for (const auto &link : hand_only)
      nhand += spheres.at(link).radii.size();
    for (auto &r : report.items())
      if (body_links.count(r.key()))
        nhand += r.value().at("spheres").get<size_t>();
    for (const auto &p : pairs)
      sphere_pairs += spheres.at(p[0].get<std::string>()).radii.size() *
                      spheres.at(p[1].get<std::string>()).radii.size();
    Json meta = {
        {"robot", composed.name},
        {"generator", "scripts/setup/build_hoi_robot.py"},
        {"body_spheres", source},
        {"hand", composed.hand_name},
        {"geometry",
         "body: the body set as fitted; hands: MuJoCo-compiled evaluation "
         "geometry of the hand links (collision meshes as convex hulls, the "
         "visual mesh of links without collision geometry) in frax link frames "
         "at qpos0, the palm's on the wrist yaw link"},
        {"settings",
         {{"hand", hs.to_json()},
          {"palm", ps.to_json()},
          {"palm_slab_group_m", group}}},
        {"num_spheres", total},
        {"num_hand_spheres", nhand},
        {"self_collision",
         {{"tree_distance", distance},
          {"body_pairs", body_pair_count},
          {"hand_pairs", kept},
          {"sphere_pairs", sphere_pairs},
          {"dropped_overlap_at_zero_pose", dropped},
          {"note",
           "pairs within one hand are left out (the dexterous terms)"}}},
        {"hand_links", report}};
    if (!refit.empty())
      meta["body_refit"] = refit;
    Json data = {{"meta", meta}, {"collision_spheres", Json::object()}};
    for (const auto &link : links) {
      Json ss = Json::array();
      const auto &s = spheres.at(link);
      for (Eigen::Index i = 0; i < s.radii.size(); ++i)
        ss.push_back({{"center", vector_json(s.centers.row(i).transpose(), 6)},
                      {"radius", rounded(s.radii[i], 6)}});
      data["collision_spheres"][link] = ss;
    }
    if (body_yaml.contains("floor_points") &&
        !body_yaml.at("floor_points").empty())
      data["floor_points"] = body_yaml.at("floor_points");
    Path out =
        ctx.roots.config / "robots" / "collision" / (composed.name + ".yml");
    write_yaml(out, data, "scripts/setup/build_hoi_robot.py");
    if (write) {
      raw["collision_spheres"] = {
          {"fitted",
           {{"source", "config:robots/collision/" + composed.name + ".yml"},
            {"note", "the body's fitted set plus spheres fitted to the hands "
                     "(scripts/setup/build_hoi_robot.py; " +
                         std::to_string(total) + " spheres, " +
                         std::to_string(nhand) + " on the hands)"},
            {"self_collision",
             {{"note",
               "the body set's " + std::to_string(body_pair_count) +
                   " link pairs plus " + std::to_string(kept) +
                   " hand-body and hand-hand pairs (more than " +
                   std::to_string(distance) +
                   " joints apart, not overlapping at the zero pose); pairs "
                   "within one hand are left to the dexterous terms"},
              {"pairs", pairs}}}}}};
      raw["default_spheres"] = "fitted";
    }
    write_config(ctx.config_path, raw);
    std::cout << "spheres: " << total << " (" << nhand
              << " on the hands); link pairs: " << body_pair_count << " body + "
              << kept << " hand (" << sphere_pairs
              << " sphere pairs); dropped (overlap at the zero pose): "
              << dropped << "\nwrote " << out << "\n";
    std::cout << (write ? "updated " + ctx.config_path.string()
                        : "config left without a sphere set")
              << "\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "build_hoi_robot: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr::setup
