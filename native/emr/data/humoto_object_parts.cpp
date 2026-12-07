#include "emr/dexterous/production_geometry.hpp"
#include "emr/dexterous/surface_grid.hpp"
#include "humoto.hpp"
#include "humoto_io.hpp"
#include "umr/random.hpp"
#include <Eigen/Geometry>
#include <iomanip>
#include <iostream>
#include <map>
#include <openssl/evp.h>
#include <set>
#define ENABLE_VHACD_IMPLEMENTATION 1
#define VHACD_DISABLE_THREADING 0
#include "third_party/vhacd/VHACD.h"
namespace fs = std::filesystem;
namespace htmr::emr::data {
namespace {
using namespace humoto_detail;
using V = Eigen::Vector3d;
HandMesh processed(HandMesh m) {
  std::vector<bool> used(m.vertices.size());
  for (auto f : m.faces)
    for (int j = 0; j < 3; ++j) {
      if (f[j] < 0 || size_t(f[j]) >= m.vertices.size())
        throw std::runtime_error("object face out of range");
      used[f[j]] = true;
    }
  std::map<std::array<int64_t, 3>, int> unique;
  std::vector<int> inverse(m.vertices.size());
  HandMesh result;
  for (size_t i = 0; i < m.vertices.size(); ++i)
    if (used[i]) {
      auto v = m.vertices[i];
      if (!v.allFinite())
        throw std::runtime_error("nonfinite object vertex");
      std::array<int64_t, 3> key;
      for (int j = 0; j < 3; ++j)
        key[j] = int64_t(std::nearbyint(v[j] * 1e8));
      auto [it, newkey] = unique.emplace(key, result.vertices.size());
      inverse[i] = it->second;
      if (newkey)
        result.vertices.push_back(v);
    }
  result.faces = m.faces;
  for (auto &f : result.faces)
    for (int j = 0; j < 3; ++j)
      f[j] = inverse[f[j]];
  return result;
}
bool watertight(const HandMesh &m) {
  std::map<std::pair<int, int>, int> edges;
  for (auto f : m.faces)
    for (int j = 0; j < 3; ++j)
      ++edges[std::minmax(f[j], f[(j + 1) % 3])];
  return !edges.empty() && std::all_of(edges.begin(), edges.end(),
                                       [](auto &e) { return e.second == 2; });
}
void stl(const fs::path &p, const HandMesh &m) {
  std::ofstream f(p, std::ios::binary);
  char header[80]{};
  f.write(header, 80);
  auto u32 = [&](uint32_t v) {
    for (int j = 0; j < 4; ++j)
      f.put(char(v >> (8 * j)));
  };
  auto fp = [&](double v) {
    float x = float(v);
    uint32_t bits;
    std::memcpy(&bits, &x, 4);
    u32(bits);
  };
  u32(m.faces.size());
  for (auto face : m.faces) {
    V normal = (m.vertices[face[1]] - m.vertices[face[0]])
                   .cross(m.vertices[face[2]] - m.vertices[face[0]]);
    double n = normal.norm();
    if (n > 1e-13)
      normal *= 1 / n;
    else
      normal.setZero();
    for (int j = 0; j < 3; ++j)
      fp(normal[j]);
    for (int k = 0; k < 3; ++k)
      for (int j = 0; j < 3; ++j)
        fp(m.vertices[face[k]][j]);
    f.put(0);
    f.put(0);
  }
  if (!f)
    throw std::runtime_error("cannot write STL " + p.string());
}
std::string hash(const HandMesh &m) {
  EVP_MD_CTX *ctx = EVP_MD_CTX_new();
  if (!ctx)
    throw std::bad_alloc();
  EVP_DigestInit_ex(ctx, EVP_sha1(), nullptr);
  for (auto &v : m.vertices)
    for (int j = 0; j < 3; ++j) {
      float x = float(v[j]);
      EVP_DigestUpdate(ctx, &x, 4);
    }
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j) {
      int64_t x = f[j];
      EVP_DigestUpdate(ctx, &x, 8);
    }
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned n;
  EVP_DigestFinal_ex(ctx, digest, &n);
  EVP_MD_CTX_free(ctx);
  std::ostringstream o;
  for (int j = 0; j < 8; ++j)
    o << std::hex << std::setfill('0') << std::setw(2) << unsigned(digest[j]);
  return o.str();
}
std::vector<HandMesh> decompose(const HandMesh &m, int count, int resolution) {
  std::vector<double> vertices;
  std::vector<uint32_t> faces;
  for (auto &v : m.vertices)
    for (int j = 0; j < 3; ++j)
      vertices.push_back(v[j]);
  for (auto &f : m.faces)
    for (int j = 0; j < 3; ++j)
      faces.push_back(f[j]);
  VHACD::IVHACD::Parameters p;
  p.m_maxConvexHulls = count;
  p.m_resolution = resolution;
  p.m_maxNumVerticesPerCH = 64;
  p.m_minimumVolumePercentErrorAllowed = .5;
  p.m_maxRecursionDepth = 12;
  p.m_shrinkWrap = true;
  p.m_fillMode = VHACD::FillMode::FLOOD_FILL;
  p.m_asyncACD = true;
  p.m_minEdgeLength = 2;
  p.m_findBestPlane = false;
  auto deleter = [](VHACD::IVHACD *p) {
    if (p)
      p->Release();
  };
  std::unique_ptr<VHACD::IVHACD, decltype(deleter)> engine(
      VHACD::CreateVHACD_ASYNC(), deleter);
  if (!engine->Compute(vertices.data(), m.vertices.size(), faces.data(),
                       m.faces.size(), p))
    throw std::runtime_error("V-HACD failed");
  while (!engine->IsReady())
    std::this_thread::sleep_for(std::chrono::microseconds(10));
  std::vector<HandMesh> out;
  for (uint32_t k = 0; k < engine->GetNConvexHulls(); ++k) {
    VHACD::IVHACD::ConvexHull hull;
    engine->GetConvexHull(k, hull);
    HandMesh h;
    for (auto &v : hull.m_points)
      h.vertices.emplace_back(v.mX, v.mY, v.mZ);
    for (auto &f : hull.m_triangles)
      h.faces.emplace_back(f.mI0, f.mI1, f.mI2);
    out.push_back(processed(std::move(h)));
  }
  if (out.empty())
    throw std::runtime_error("V-HACD produced no parts");
  return out;
}
V closest(const V &p, const V &a, const V &b, const V &c) {
  V ab = b - a, ac = c - a, ap = p - a;
  double d1 = ab.dot(ap), d2 = ac.dot(ap);
  if (d1 <= 0 && d2 <= 0)
    return a;
  V bp = p - b;
  double d3 = ab.dot(bp), d4 = ac.dot(bp);
  if (d3 >= 0 && d4 <= d3)
    return b;
  double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0)
    return a + (d1 / (d1 - d3)) * ab;
  V cp = p - c;
  double d5 = ab.dot(cp), d6 = ac.dot(cp);
  if (d6 >= 0 && d5 <= d6)
    return c;
  double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0)
    return a + (d2 / (d2 - d6)) * ac;
  double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
    return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
  double denominator = va + vb + vc;
  if (denominator == 0)
    return a;
  return a + (vb / denominator) * ab + (vc / denominator) * ac;
}
double distance(const HandMesh &m, const V &p) {
  double d = INFINITY;
  for (auto f : m.faces)
    d = std::min(d, (p - closest(p, m.vertices[f[0]], m.vertices[f[1]],
                                 m.vertices[f[2]]))
                        .squaredNorm());
  return std::sqrt(d);
}
Json check_parts(const HandMesh &m, const std::vector<HandMesh> &parts) {
  constexpr int N = 20000;
  auto surf = hand_sample_surface(m, N, 0).points;
  std::vector<double> gap(N, INFINITY), outside;
  for (auto &p : parts) {
    std::vector<bool> inside(N, false);
    if (watertight(p))
      inside = hand_surface_mesh_inside(p, surf, 0);
    for (int j = 0; j < N; ++j)
      gap[j] = std::min(gap[j], inside[j] ? 0. : distance(p, surf[j]));
  }
  umr::Pcg64 rng(0);
  HandPoints points;
  for (auto &p : parts) {
    auto s = hand_sample_surface(p, std::max(200, N / int(parts.size())),
                                 int(rng.bounded(999999999)))
                 .points;
    points.insert(points.end(), s.begin(), s.end());
  }
  bool closed = watertight(m);
  std::vector<bool> inside(points.size(), false);
  if (closed)
    inside = hand_surface_mesh_inside(m, points, 0);
  for (size_t j = 0; j < points.size(); ++j)
    if (!inside[j])
      outside.push_back(distance(m, points[j]));
  if (outside.empty())
    outside.push_back(0);
  auto pct = [](std::vector<double> a, double q) {
    std::sort(a.begin(), a.end());
    double i = (a.size() - 1) * q;
    size_t k = size_t(i);
    return std::nearbyint(
               1e5 *
               (a[k] + (a[std::min(k + 1, a.size() - 1)] - a[k]) * (i - k))) /
           100.;
  };
  return {{"parts", parts.size()},
          {"mesh_watertight", closed},
          {"outside_mm",
           {{"p50", pct(outside, .5)},
            {"p95", pct(outside, .95)},
            {"max", pct(outside, 1)}}},
          {"uncovered_mm", {{"p95", pct(gap, .95)}, {"max", pct(gap, 1)}}}};
}
} // namespace
int humoto_object_parts_main(int argc, char **argv) {
  std::vector<std::string> sequences, objects;
  fs::path out;
  int max_parts = 32, resolution = 200000;
  bool overwrite = false;
  try {
    for (int i = 1; i < argc; ++i) {
      std::string key = argv[i], value;
      if (key == "--") {
        while (++i < argc)
          sequences.emplace_back(argv[i]);
        break;
      }
      auto eq = key.starts_with("--") ? key.find('=') : std::string::npos;
      if (eq != std::string::npos) {
        value = key.substr(eq + 1);
        key.resize(eq);
      }
      if (key == "--help" || key == "-h") {
        std::cout << "Convex parts of converted HUMOTO objects.\nUsage: "
                     "humoto-object-parts sequences ... [--objects names ...] "
                     "[--out-dir PATH] [--max-parts N] [--resolution N] "
                     "[--overwrite]\n";
        return 0;
      }
      if (key == "--overwrite") {
        if (eq != std::string::npos)
          throw std::invalid_argument("flag takes no value");
        overwrite = true;
      } else if (key == "--objects") {
        objects.clear();
        if (eq != std::string::npos)
          objects.push_back(value);
        else
          while (i + 1 < argc && !std::string(argv[i + 1]).starts_with('-'))
            objects.emplace_back(argv[++i]);
      } else if (key == "--out-dir" || key == "--max-parts" ||
                 key == "--resolution") {
        if (eq == std::string::npos)
          value = argument(i, argc, argv, key);
        if (key == "--out-dir")
          out = value;
        else {
          size_t n;
          int number = std::stoi(value, &n);
          if (n != value.size() || number <= 0)
            throw std::invalid_argument("expected positive integer");
          (key == "--max-parts" ? max_parts : resolution) = number;
        }
      } else if (key.starts_with('-'))
        throw std::invalid_argument("unrecognized argument: " + key);
      else
        sequences.push_back(key);
    }
    if (sequences.empty())
      throw std::invalid_argument("sequences are required");
  } catch (const std::exception &e) {
    std::cerr << "humoto-object-parts: " << e.what() << '\n';
    return 2;
  }
  try {
    auto r = humoto_detail::roots();
    if (out.empty())
      out = r.data / "datasets/hoi/humoto_parts";
    for (auto &seq : sequences) {
      auto cache = umr::load_cache(r.data / "datasets/hoi/humoto_smplx" /
                                   (seq + ".npz"));
      auto names = strings(field(cache, "object_names"));
      auto vertices = umr::array_tensor(field(cache, "object_vertices"))
                          .to(at::kDouble)
                          .contiguous(),
           faces = umr::array_tensor(field(cache, "object_faces"))
                       .to(at::kLong)
                       .contiguous(),
           vo = umr::array_tensor(field(cache, "object_vertex_offsets"))
                    .to(at::kLong)
                    .contiguous(),
           fo = umr::array_tensor(field(cache, "object_face_offsets"))
                    .to(at::kLong)
                    .contiguous();
      for (size_t k = 0; k < names.size(); ++k) {
        auto &name = names[k];
        if (!objects.empty() &&
            std::find(objects.begin(), objects.end(), name) == objects.end())
          continue;
        HandMesh mesh;
        int64_t first = vo[k].item<int64_t>(), last = vo[k + 1].item<int64_t>();
        for (int64_t j = first; j < last; ++j)
          mesh.vertices.emplace_back(vertices[j][0].item<double>(),
                                     vertices[j][1].item<double>(),
                                     vertices[j][2].item<double>());
        first = fo[k].item<int64_t>();
        last = fo[k + 1].item<int64_t>();
        for (int64_t j = first; j < last; ++j)
          mesh.faces.emplace_back(faces[j][0].item<int64_t>(),
                                  faces[j][1].item<int64_t>(),
                                  faces[j][2].item<int64_t>());
        auto h = hash(mesh);
        auto folder = out / name, report = folder / "parts_report.json";
        if (fs::is_regular_file(report)) {
          auto old = read_json(report);
          if (old.value("mesh_hash", "") != h)
            throw std::runtime_error(
                seq + ": object " + name +
                " has another mesh than the one decomposed before (" +
                old.value("sequence", "") + ")");
          if (!overwrite) {
            std::cout << name << ": exists (" << old["check"]["parts"]
                      << " parts)\n";
            continue;
          }
        }
        mesh = processed(std::move(mesh));
        auto parts = decompose(mesh, max_parts, resolution);
        fs::create_directories(folder / "collision");
        Json geoms = Json::array();
        for (size_t j = 0; j < parts.size(); ++j) {
          std::ostringstream filename;
          filename << "collision/part_" << std::setfill('0') << std::setw(2)
                   << j << ".stl";
          stl(folder / filename.str(), parts[j]);
          geoms.push_back({{"file", filename.str()}, {"type", "mesh"}});
        }
        write_json(folder / "collision.json", {{"geoms", geoms}});
        stl(folder / "mesh.stl", mesh);
        auto check = check_parts(mesh, parts);
        write_json(report, {{"object", name},
                            {"sequence", seq},
                            {"mesh_hash", h},
                            {"tool", "vhacdx via trimesh"},
                            {"max_parts", max_parts},
                            {"resolution", resolution},
                            {"check", check}});
        Json line = {{"object", name}};
        for (auto it = check.begin(); it != check.end(); ++it)
          line[it.key()] = it.value();
        std::cout << line.dump() << std::endl;
      }
    }
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "humoto-object-parts: " << e.what() << '\n';
    return 1;
  }
}
} // namespace htmr::emr::data
