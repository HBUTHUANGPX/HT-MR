#include "raw_mesh.hpp"
#include <algorithm>
#include <bit>
#include <cstring>
#include <fstream>
#include <sstream>

namespace htmr::emr::hoi {
namespace {
struct Property {
  std::string type, name, count;
};
struct Element {
  std::string name;
  size_t count;
  std::vector<Property> properties;
};
size_t width(const std::string &t) {
  if (t == "char" || t == "uchar" || t == "int8" || t == "uint8")
    return 1;
  if (t == "short" || t == "ushort" || t == "int16" || t == "uint16")
    return 2;
  if (t == "int" || t == "uint" || t == "int32" || t == "uint32" ||
      t == "float" || t == "float32")
    return 4;
  if (t == "double" || t == "float64")
    return 8;
  throw std::invalid_argument("unsupported PLY scalar " + t);
}
double scalar(std::istream &in, const std::string &type, bool ascii,
              bool little) {
  if (ascii) {
    double x;
    if (!(in >> x))
      throw std::invalid_argument("truncated ASCII PLY");
    if (type == "float" || type == "float32")
      return double(float(x));
    return x;
  }
  size_t n = width(type);
  char bytes[8]{};
  if (!in.read(bytes, n))
    throw std::invalid_argument("truncated binary PLY");
  if (little != (std::endian::native == std::endian::little))
    std::reverse(bytes, bytes + n);
  auto get = [&]<class T>() {
    T v;
    std::memcpy(&v, bytes, sizeof(T));
    return double(v);
  };
  if (type == "float" || type == "float32")
    return get.operator()<float>();
  if (type == "double" || type == "float64")
    return get.operator()<double>();
  bool u = type == "uchar" || type == "ushort" || type == "uint" ||
           type.starts_with("uint");
  if (n == 1)
    return u ? get.operator()<uint8_t>() : get.operator()<int8_t>();
  if (n == 2)
    return u ? get.operator()<uint16_t>() : get.operator()<int16_t>();
  return u ? get.operator()<uint32_t>() : get.operator()<int32_t>();
}
int index(double x) {
  if (!std::isfinite(x) || x < 0 || x > INT_MAX || std::floor(x) != x)
    throw std::invalid_argument("invalid mesh vertex index");
  return static_cast<int>(x);
}
// trimesh.geometry.triangulate_quads: tris, first halves of all quads,
// second halves of all quads, then polygon fans. Do not interleave quad halves.
std::vector<Eigen::Vector3i>
triangulate(const std::vector<std::vector<int>> &polygons) {
  std::vector<Eigen::Vector3i> out;
  for (const auto &p : polygons)
    if (p.size() == 3)
      out.emplace_back(p[0], p[1], p[2]);
  for (const auto &p : polygons)
    if (p.size() == 4)
      out.emplace_back(p[0], p[1], p[2]);
  for (const auto &p : polygons)
    if (p.size() == 4)
      out.emplace_back(p[2], p[3], p[0]);
  for (const auto &p : polygons)
    if (p.size() > 4)
      for (size_t j = 1; j + 1 < p.size(); ++j)
        out.emplace_back(p[0], p[j], p[j + 1]);
  return out;
}
RawMesh read(const std::filesystem::path &path, bool faces) {
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::invalid_argument("cannot open mesh: " + path.string());
  RawMesh mesh;
  std::vector<std::vector<int>> polygons;
  std::string line;
  if (path.extension() == ".obj") {
    while (std::getline(in, line)) {
      std::istringstream s(line);
      std::string key;
      s >> key;
      if (key == "v") {
        Vec3 v;
        if (!(s >> v.x() >> v.y() >> v.z()) || !v.allFinite())
          throw std::invalid_argument("invalid OBJ vertex");
        mesh.vertices.push_back(v);
      } else if (key == "f" && faces) {
        std::vector<int> polygon;
        std::string token;
        while (s >> token) {
          if (token.starts_with("#"))
            break;
          if (token.find('/') != std::string::npos)
            throw std::invalid_argument(
                "textured/normal-index OBJ face requires original vertex "
                "remapping; unsupported");
          size_t used = 0;
          long long id = std::stoll(token, &used);
          if (used != token.size() || id == 0)
            throw std::invalid_argument("invalid OBJ index");
          polygon.push_back(index(id < 0 ? double(mesh.vertices.size()) + id
                                         : double(id - 1)));
        }
        if (polygon.size() < 3)
          throw std::invalid_argument("OBJ face has fewer than three vertices");
        // Untextured OBJ parser fans each polygon in source order.
        for (size_t j = 1; j + 1 < polygon.size(); ++j)
          mesh.faces.emplace_back(polygon[0], polygon[j], polygon[j + 1]);
      }
    }
  } else if (path.extension() == ".ply") {
    if (!std::getline(in, line) || (line != "ply" && line != "ply\r"))
      throw std::invalid_argument("invalid PLY header");
    std::vector<Element> elements;
    bool ascii = false, little = true, format = false, end = false;
    while (std::getline(in, line)) {
      std::istringstream s(line);
      std::string key;
      s >> key;
      if (key == "format") {
        std::string f, version;
        s >> f >> version;
        if (version != "1.0")
          throw std::invalid_argument("unsupported PLY version");
        ascii = f == "ascii";
        little = f != "binary_big_endian";
        if (!ascii && f != "binary_little_endian" && f != "binary_big_endian")
          throw std::invalid_argument("unsupported PLY format");
        format = true;
      } else if (key == "element") {
        Element e;
        if (!(s >> e.name >> e.count) || e.count > 100000000)
          throw std::invalid_argument("invalid PLY element");
        elements.push_back(e);
      } else if (key == "property") {
        if (elements.empty())
          throw std::invalid_argument("PLY property before element");
        Property p;
        s >> p.type;
        if (p.type == "list") {
          s >> p.count >> p.type >> p.name;
          width(p.count);
        } else
          s >> p.name;
        width(p.type);
        elements.back().properties.push_back(p);
      } else if (key == "end_header") {
        end = true;
        break;
      }
    }
    if (!format || !end)
      throw std::invalid_argument("incomplete PLY header");
    for (const auto &e : elements)
      for (size_t row = 0; row < e.count; ++row) {
        Vec3 v = Vec3::Zero();
        int xyz = 0;
        std::vector<int> polygon;
        for (const auto &p : e.properties) {
          if (!p.count.empty()) {
            double n = scalar(in, p.count, ascii, little);
            if (!std::isfinite(n) || n < 0 || n > 10000000 ||
                std::floor(n) != n)
              throw std::invalid_argument("invalid PLY list length");
            bool face =
                faces && e.name == "face" &&
                (p.name == "vertex_indices" || p.name == "vertex_index");
            if (faces && e.name == "face" && p.name == "texcoord")
              throw std::invalid_argument("textured PLY requires original UV "
                                          "vertex remapping; unsupported");
            for (size_t j = 0; j < size_t(n); ++j) {
              double x = scalar(in, p.type, ascii, little);
              if (face)
                polygon.push_back(index(x));
            }
          } else {
            double x = scalar(in, p.type, ascii, little);
            if (e.name == "vertex") {
              int d = p.name == "x"   ? 0
                      : p.name == "y" ? 1
                      : p.name == "z" ? 2
                                      : -1;
              if (d >= 0) {
                v[d] = x;
                xyz |= 1 << d;
              }
            }
          }
        }
        if (e.name == "vertex") {
          if (xyz != 7 || !v.allFinite())
            throw std::invalid_argument("invalid PLY vertex");
          mesh.vertices.push_back(v);
        } else if (e.name == "face" && faces) {
          if (polygon.size() < 3)
            throw std::invalid_argument(
                "PLY face has fewer than three vertices");
          polygons.push_back(std::move(polygon));
        }
      }
    if (faces)
      mesh.faces = triangulate(polygons);
  } else
    throw std::invalid_argument("mesh must be PLY or OBJ");
  if (mesh.vertices.empty())
    throw std::invalid_argument("empty mesh");
  for (const auto &f : mesh.faces)
    for (int d = 0; d < 3; ++d)
      if (size_t(f[d]) >= mesh.vertices.size())
        throw std::invalid_argument("face index outside mesh");
  return mesh;
}
} // namespace
Points load_raw_mesh_vertices(const std::filesystem::path &path) {
  return read(path, false).vertices;
}
RawMesh load_raw_mesh(const std::filesystem::path &path) {
  return read(path, true);
}
} // namespace htmr::emr::hoi
