#include "derive_dex5.hpp"
#include "common.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <libqhull_r/qhull_ra.h>
#include <limits>
#include <manifold/manifold.h>
#include <map>
#include <numeric>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
namespace htmr::emr::setup::dex5_detail {
namespace {
using V = Eigen::Vector3d;
using Path = std::filesystem::path;
void require(bool ok, const std::string &message) {
  if (!ok)
    throw std::invalid_argument(message);
}
std::string read(const Path &path) {
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("cannot read " + path.string());
  std::string raw{std::istreambuf_iterator<char>(in), {}};
  std::string text;
  for (size_t i = 0; i < raw.size(); ++i) {
    if (raw[i] == '\r') {
      text += '\n';
      if (i + 1 < raw.size() && raw[i + 1] == '\n')
        ++i;
    } else
      text += raw[i];
  }
  return text;
}
void write(const Path &path, const std::string &text) {
  std::ofstream out(path, std::ios::binary);
  out << text;
  if (!out)
    throw std::runtime_error("cannot write " + path.string());
}
double sum(const std::vector<double> &a, size_t first, size_t n) {
  if (n < 8) {
    double out = -0.;
    for (size_t i = 0; i < n; ++i)
      out += a[first + i];
    return out;
  }
  if (n <= 128) {
    std::array<double, 8> v;
    std::copy_n(a.begin() + first, 8, v.begin());
    size_t i = 8;
    for (; i < n - n % 8; i += 8)
      for (size_t j = 0; j < 8; ++j)
        v[j] += a[first + i + j];
    double out =
        ((v[0] + v[1]) + (v[2] + v[3])) + ((v[4] + v[5]) + (v[6] + v[7]));
    for (; i < n; ++i)
      out += a[first + i];
    return out;
  }
  size_t half = (n / 2) & ~size_t(7);
  return sum(a, first, half) + sum(a, first + half, n - half);
}
V cross(const HandMesh &m, const Eigen::Vector3i &f) {
  return (m.vertices[f[1]] - m.vertices[f[0]])
      .cross(m.vertices[f[2]] - m.vertices[f[1]]);
}
double length(const V &v) {
  return std::sqrt((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]);
}
struct Cell {
  int64_t x, y, z;
  bool operator==(const Cell &) const = default;
};
struct Hash {
  size_t operator()(const Cell &c) const {
    size_t h = std::hash<int64_t>{}(c.x);
    h ^= std::hash<int64_t>{}(c.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= std::hash<int64_t>{}(c.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};
constexpr std::array<const char *, 5> fingers{"thumb", "index", "middle",
                                              "ring", "pinky"};
std::string fixed(double x) {
  std::ostringstream o;
  o << std::fixed << std::setprecision(6) << x;
  return o.str();
}
std::string joint(const std::string &name, const std::string &parent,
                  const std::string &xyz) {
  return "  <joint name=\"" + name +
         "_fix\" type=\"fixed\">\n    <origin xyz=\"" + xyz +
         "\" rpy=\"0 0 0\"/>\n    <parent link=\"" + parent +
         "\"/>\n    <child link=\"" + name + "\"/>\n  </joint>\n";
}
} // namespace
HandPoints remove_close(const HandPoints &points, double radius) {
  require(std::isfinite(radius) && radius > 0,
          "sample radius must be finite and positive");
  std::unordered_map<Cell, std::vector<size_t>, Hash> cells;
  std::vector<Cell> keys;
  keys.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto &p = points[i];
    require(p.allFinite(), "nonfinite surface point");
    Cell c{int64_t(std::floor(p.x() / radius)),
           int64_t(std::floor(p.y() / radius)),
           int64_t(std::floor(p.z() / radius))};
    keys.push_back(c);
    cells[c].push_back(i);
  }
  // Pair order does not affect degrees or the union of rejected indices.
  auto pairs = [&](auto visit) {
    for (size_t i = 0; i < points.size(); ++i) {
      auto c = keys[i];
      for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
          for (int dz = -1; dz <= 1; ++dz) {
            auto it = cells.find({c.x + dx, c.y + dy, c.z + dz});
            if (it == cells.end())
              continue;
            for (size_t j : it->second)
              if (j > i) {
                V d = points[i] - points[j];
                if ((d.x() * d.x() + d.y() * d.y()) + d.z() * d.z() <=
                    radius * radius)
                  visit(i, j);
              }
          }
    }
  };
  std::vector<size_t> degree(points.size());
  pairs([&](size_t i, size_t j) {
    ++degree[i];
    ++degree[j];
  });
  std::vector<bool> keep(points.size(), true);
  pairs([&](size_t i, size_t j) {
    keep[degree[i] >= degree[j] ? i : j] = false;
  });
  HandPoints out;
  for (size_t i = 0; i < points.size(); ++i)
    if (keep[i])
      out.push_back(points[i]);
  return out;
}
HandMesh convex_shell(const HandPoints &points) {
  require(points.size() >= 4, "convex shell needs four points");
  std::vector<double> xyz;
  xyz.reserve(points.size() * 3);
  for (const auto &p : points) {
    require(p.allFinite(), "nonfinite hull vertex");
    for (int j = 0; j < 3; ++j)
      xyz.push_back(p[j]);
  }
  qhT state;
  qhT *qh = &state;
  qh_zero(qh, stderr);
  struct Cleanup {
    qhT *q;
    ~Cleanup() {
      qh_freeqhull(q, !qh_ALL);
      int a, b;
      qh_memfreeshort(q, &a, &b);
    }
  } cleanup{qh};
  char flags[] = "qhull Qt QbB Pp";
  int status = qh_new_qhull(qh, 3, int(points.size()), xyz.data(), False, flags,
                            nullptr, stderr);
  if (status) {
    qh_freeqhull(qh, !qh_ALL);
    int a, b;
    qh_memfreeshort(qh, &a, &b);
    qh_zero(qh, stderr);
    xyz.clear();
    for (const auto &p : points)
      for (int j = 0; j < 3; ++j)
        xyz.push_back(p[j]);
    char fallback[] = "qhull Qt QJ";
    status = qh_new_qhull(qh, 3, int(points.size()), xyz.data(), False,
                          fallback, nullptr, stderr);
  }
  if (status)
    throw std::runtime_error("Dex5 Qhull failed with status " +
                             std::to_string(status));
  qh_triangulate(qh);
  std::vector<int> ids;
  vertexT *vertex;
  FORALLvertices ids.push_back(qh_pointid(qh, vertex->point));
  std::sort(ids.begin(), ids.end());
  HandMesh out;
  std::vector<int> remap(points.size(), -1);
  for (int id : ids) {
    remap[id] = int(out.vertices.size());
    out.vertices.push_back(points[id]);
  }
  facetT *facet;
  FORALLfacets {
    if (facet->upperdelaunay)
      continue;
    require(qh_setsize(qh, facet->vertices) == 3, "nontriangular hull facet");
    Eigen::Vector3i f;
    for (int j = 0; j < 3; ++j)
      f[j] = remap[qh_pointid(
          qh, static_cast<vertexT *>(SETelem_(facet->vertices, j))->point)];
    if (length(cross(out, f)) > 1e-13)
      out.faces.push_back(f);
  }
  // Trimesh orients Qhull's raw simplices against the area-weighted surface
  // centroid, then reverses all three indices of backward faces.
  std::vector<double> weights;
  V weighted = V::Zero();
  for (auto f : out.faces) {
    double w = .5 * length(cross(out, f));
    weights.push_back(w);
    weighted +=
        ((out.vertices[f[0]] + out.vertices[f[1]] + out.vertices[f[2]]) / 3.) *
        w;
  }
  V center = weighted / sum(weights, 0, weights.size());
  for (auto &f : out.faces) {
    V n = cross(out, f);
    n *= 1. / length(n);
    V c = (out.vertices[f[0]] + out.vertices[f[1]] + out.vertices[f[2]]) / 3.;
    V d = c - center;
    if ((n.x() * d.x() + n.y() * d.y()) + n.z() * d.z() < 0)
      std::swap(f[0], f[2]);
  }
  require(!out.faces.empty(), "empty convex shell");
  return out;
}
double volume(const HandMesh &m) {
  std::vector<double> values;
  for (auto f : m.faces)
    values.push_back(
        cross(m, f).x() *
        ((m.vertices[f[0]].x() + m.vertices[f[1]].x()) + m.vertices[f[2]].x()));
  return sum(values, 0, values.size()) / 6.;
}
double area(const HandMesh &m) {
  std::vector<double> values;
  for (auto f : m.faces)
    values.push_back(.5 * length(cross(m, f)));
  return sum(values, 0, values.size());
}
V tip_offset(const HandMesh &m) {
  require(!m.vertices.empty(), "empty distal mesh");
  double hi = -INFINITY;
  for (auto &v : m.vertices)
    hi = std::max(hi, v.x());
  V out = V::Zero();
  size_t n = 0;
  for (auto &v : m.vertices)
    if (v.x() > hi - .002) {
      out += v;
      ++n;
    }
  return out / double(n);
}
HandMesh fingertip_cap(const HandMesh &hull) {
  double hi = -INFINITY;
  for (auto &v : hull.vertices)
    hi = std::max(hi, v.x());
  HandMesh out;
  out.vertices = hull.vertices;
  for (auto f : hull.faces) {
    V n = cross(hull, f);
    double norm = length(n);
    double x = ((hull.vertices[f[0]].x() + hull.vertices[f[1]].x()) +
                hull.vertices[f[2]].x()) /
               3.;
    if (x > hi - .006 && norm > 1e-13 && n.y() * (1. / norm) >= -.3)
      out.faces.push_back(f);
  }
  require(!out.faces.empty(), "empty fingertip cap");
  return out;
}
HandMesh slab_union(const HandMesh &mesh, int axis, double slab, double pad) {
  require(axis >= 0 && axis < 3 && std::isfinite(slab) && slab > 0 &&
              std::isfinite(pad) && pad >= 0,
          "invalid palm slab parameters");
  auto samples =
      remove_close(hand_sample_surface(mesh, 360000, 0).points, .0007);
  if (samples.size() > 120000)
    samples.resize(120000);
  HandPoints points = mesh.vertices;
  points.insert(points.end(), samples.begin(), samples.end());
  require(!points.empty(), "empty palm mesh");
  double lo = INFINITY, hi = -INFINITY;
  for (auto &v : points) {
    lo = std::min(lo, v[axis]);
    hi = std::max(hi, v[axis]);
  }
  // np.arange uses the representable difference (start+step)-start.
  const double step = (lo + slab) - lo;
  const size_t count = size_t(std::ceil((hi - lo) / slab));
  std::vector<manifold::Manifold> parts;
  for (size_t i = 0; i < count; ++i) {
    double a = lo + double(i) * step;
    HandPoints selected;
    for (auto &v : points)
      if (v[axis] >= a - pad && v[axis] <= a + slab + pad)
        selected.push_back(v);
    if (selected.size() < 4)
      continue;
    auto hull = convex_shell(selected);
    manifold::MeshGL input;
    for (auto &v : hull.vertices)
      for (int j = 0; j < 3; ++j)
        input.vertProperties.push_back(float(v[j]));
    for (auto &f : hull.faces)
      for (int j = 0; j < 3; ++j)
        input.triVerts.push_back(f[j]);
    parts.emplace_back(input);
    if (parts.back().Status() != manifold::Manifold::Error::NoError ||
        parts.back().Volume() <= 0)
      throw std::runtime_error("palm slab is not a positive manifold");
  }
  require(!parts.empty(), "no palm slab hulls");
  while (parts.size() > 1) {
    std::vector<manifold::Manifold> next;
    for (size_t i = 0; i + 1 < parts.size(); i += 2)
      next.push_back(parts[i] + parts[i + 1]);
    if (parts.size() % 2)
      next.push_back(parts.back());
    parts = std::move(next);
  }
  if (parts[0].Status() != manifold::Manifold::Error::NoError ||
      parts[0].IsEmpty())
    throw std::runtime_error("palm slab union failed");
  auto result = parts[0].GetMeshGL();
  HandMesh out;
  for (size_t i = 0; i < result.vertProperties.size(); i += result.numProp)
    out.vertices.emplace_back(result.vertProperties[i],
                              result.vertProperties[i + 1],
                              result.vertProperties[i + 2]);
  for (size_t i = 0; i < result.triVerts.size(); i += 3)
    out.faces.emplace_back(result.triVerts[i], result.triVerts[i + 1],
                           result.triVerts[i + 2]);
  std::map<std::pair<int, int>, int> edges;
  for (auto f : out.faces)
    for (int j = 0; j < 3; ++j) {
      int a = f[j], b = f[(j + 1) % 3];
      ++edges[std::minmax(a, b)];
    }
  for (auto [edge, n] : edges)
    require(n == 2, "palm slab union is not watertight");
  return out;
}
void write_stl(const Path &path, const HandMesh &m) {
  std::ofstream out(path, std::ios::binary);
  std::array<char, 80> header{};
  out.write(header.data(), header.size());
  auto u32 = [&](uint32_t v) {
    for (int i = 0; i < 4; ++i)
      out.put(char((v >> (8 * i)) & 255));
  };
  auto fp = [&](float v) { u32(std::bit_cast<uint32_t>(v)); };
  require(m.faces.size() <= UINT32_MAX, "STL face count overflow");
  u32(uint32_t(m.faces.size()));
  for (auto f : m.faces) {
    V n = cross(m, f);
    double norm = length(n);
    if (norm > 1e-13)
      n *= 1. / norm;
    else
      n.setZero();
    for (int j = 0; j < 3; ++j)
      fp(float(n[j]));
    for (int k = 0; k < 3; ++k)
      for (int j = 0; j < 3; ++j)
        fp(float(m.vertices[f[k]][j]));
    out.put(0);
    out.put(0);
  }
  if (!out)
    throw std::runtime_error("cannot write STL " + path.string());
}
Json derive(const std::string &side, const Path &src_root, const Path &dst_root,
            const Path &assets) {
  require(side == "right" || side == "left", "Dex5 side must be right or left");
  std::string s = side == "right" ? "R" : "L";
  Path src = src_root / ("Dex5-URDF-" + s), dst = dst_root / ("Dex5-URDF-" + s);
  Path urdf = dst / ("dex5_" + side + "_emr.urdf");
  // Preserve the lexical assets-relative contract, but reject escaping paths
  // before creating directories or reading vendor geometry.
  auto relative =
      std::filesystem::absolute(urdf).lexically_normal().lexically_relative(
          std::filesystem::absolute(assets).lexically_normal());
  require(!relative.empty() && *relative.begin() != "..",
          "output URDF must be beneath assets root");
  std::filesystem::create_directories(dst / "collision");
  std::string text = read(src / ("Dex5-URDF-" + s + ".urdf")), extra;
  Json tips = Json::object(), caps = Json::object(), hulls = Json::object();
  for (int k = 0; k < 5; ++k) {
    std::string finger = fingers[k],
                parent = "Link_" + std::to_string(k + 1) + "4" + s;
    require(text.find("<link name=\"" + parent + "\"") != std::string::npos,
            src.filename().string() + ": no link " + parent);
    V xyz = tip_offset(load_hand_mesh(src / "meshes" / (parent + ".STL")));
    tips[finger] = {
        {"parent", parent},
        {"xyz_m", Json::array({rounded(xyz.x(), 6), rounded(xyz.y(), 6),
                               rounded(xyz.z(), 6)})}};
    std::string name = finger + "_tip_" + s;
    extra +=
        "  <link name=\"" + name + "\"/>\n" +
        joint(name, parent,
              fixed(xyz.x()) + " " + fixed(xyz.y()) + " " + fixed(xyz.z()));
  }
  if (side == "right")
    for (int k = 0; k < 5; ++k) {
      std::string finger = fingers[k],
                  parent = "Link_" + std::to_string(k + 1) + "4" + s,
                  name = finger + "_cap_" + s;
      auto cap = fingertip_cap(convex_shell(
          load_hand_mesh(src / "meshes" / (parent + ".STL")).vertices));
      write_stl(dst / "collision" / (name + ".stl"), cap);
      caps[finger] = {{"faces", cap.faces.size()},
                      {"area_mm2", rounded(area(cap) * 1e6, 1)}};
      extra += "  <link name=\"" + name +
               "\">\n    <collision>\n      <origin xyz=\"0 0 0\" rpy=\"0 0 "
               "0\"/>\n      <geometry>\n        <mesh filename=\"collision/" +
               name +
               ".stl\"/>\n      </geometry>\n    </collision>\n  </link>\n" +
               joint(name, parent, "0 0 0");
    }
  size_t n_vendor = 0, pos = 0;
  while ((pos = text.find("<collision>", pos)) != std::string::npos) {
    ++n_vendor;
    pos += 11;
  }
  text = std::regex_replace(text, std::regex("</robot>\\s*$"),
                            extra + "</robot>\n");
  const std::regex pattern(
      R"re((<collision>\s*<origin[^>]*/>\s*<geometry>\s*)<mesh filename="meshes/([^"]+)"\s*/>)re");
  std::string output;
  size_t end = 0;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), pattern);
       it != std::sregex_iterator(); ++it) {
    const auto &match = *it;
    std::string name = match[2];
    Path stem = Path(name).stem();
    if (!hulls.contains(name)) {
      auto mesh = load_hand_mesh(src / "meshes" / name);
      auto hull = name.starts_with("base_link") ? slab_union(mesh)
                                                : convex_shell(mesh.vertices);
      write_stl(dst / "collision" / (stem.string() + ".stl"), hull);
      hulls[name] = {{"faces", hull.faces.size()},
                     {"volume_ratio", rounded(volume(mesh) / volume(hull), 3)}};
    }
    output += text.substr(end, size_t(match.position()) - end) +
              match[1].str() + "<mesh filename=\"collision/" + stem.string() +
              ".stl\"/>";
    end = size_t(match.position() + match.length());
  }
  output += text.substr(end);
  require(hulls.size() == n_vendor, src.filename().string() + ": replaced " +
                                        std::to_string(hulls.size()) + " of " +
                                        std::to_string(n_vendor) +
                                        " collision meshes");
  write(urdf, output);
  Path link = dst / "meshes";
  if (std::filesystem::is_symlink(link) || std::filesystem::exists(link)) {
    require(
        !std::filesystem::is_directory(std::filesystem::symlink_status(link)),
        "refusing to unlink meshes directory");
    std::filesystem::remove(link);
  }
  std::filesystem::create_directory_symlink(
      std::filesystem::absolute(src / "meshes")
          .lexically_normal()
          .lexically_relative(
              std::filesystem::absolute(dst).lexically_normal()),
      link);
  return {{"urdf", relative.generic_string()},
          {"tips", tips},
          {"collision_hulls", hulls},
          {"fingertip_caps", caps}};
}
} // namespace htmr::emr::setup::dex5_detail
namespace htmr::emr::setup {
int derive_dex5_main(int argc, char **argv) {
  try {
    std::string src = "robots/unitree_dex5", dst = "robots/unitree_dex5_emr";
    for (int i = 1; i < argc; ++i) {
      std::string key = argv[i], value;
      auto eq = key.find('=');
      if (eq != std::string::npos) {
        value = key.substr(eq + 1);
        key.resize(eq);
      } else if (key != "--help" && key != "-h") {
        if (i + 1 >= argc || std::string(argv[i + 1]).starts_with("--") ||
            std::string(argv[i + 1]) == "-h")
          throw std::invalid_argument("missing value for " + key);
        value = argv[++i];
      }
      if (key == "--help" || key == "-h") {
        std::cout << "Derive Dex5 collision shells, fingertip frames and right "
                     "fingertip caps.\nUsage: derive-dex5 [--src "
                     "robots/unitree_dex5] [--dst "
                     "robots/unitree_dex5_emr]\nPaths are assets-relative.\n";
        return 0;
      }
      if (key == "--src")
        src = value;
      else if (key == "--dst")
        dst = value;
      else
        throw std::invalid_argument("unrecognized argument: " + key);
    }
    auto roots = setup_roots();
    dex5_detail::Json info = dex5_detail::Json::object();
    for (const char *side : {"right", "left"})
      info[side] = dex5_detail::derive(side, roots.assets / src,
                                       roots.assets / dst, roots.assets);
    std::ofstream out(roots.assets / dst / "SOURCE.txt");
    out << "Derived by scripts/setup/derive_dex5.py from " << src
        << " (unitree_ros dex5_1): the vendor URDFs plus fixed fingertip links "
           "<finger>_tip_{R,L}, convex-hull collision meshes (collision/) and "
           "fingertip caps <finger>_cap_R; meshes/ links to the vendor "
           "meshes.\n"
        << info.dump(1) << '\n';
    if (!out)
      throw std::runtime_error("cannot write SOURCE.txt");
    for (auto &[side, d] : info.items()) {
      std::cout << side << ' ' << d["urdf"].get<std::string>() << " {";
      bool first = true;
      for (auto &[finger, t] : d["tips"].items()) {
        if (!first)
          std::cout << ", ";
        first = false;
        std::cout << '\'' << finger << "': " << t["xyz_m"].dump();
      }
      std::cout << "}\n";
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "derive_dex5: " << e.what() << '\n';
    return 2;
  }
}
} // namespace htmr::emr::setup
