#include "emr/vis/glyph_atlas_data.hpp"
#include "render.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>

namespace htmr::emr::vis {
namespace {
using V3 = Eigen::Vector3d;
using F3 = Eigen::Vector3f;
using F4 = Eigen::Vector4f;
constexpr double pi = 3.14159265358979323846;
void need(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
void points(const Matrix &p) {
  need(p.cols() == 3 && p.allFinite(), "render points must be finite N x 3");
}
size_t image_size(int w, int h) {
  need(w > 0 && h > 0, "image dimensions must be positive");
  need(size_t(w) <= std::numeric_limits<size_t>::max() / size_t(h) / 3,
       "image dimensions overflow");
  return size_t(w) * h * 3;
}
void image_check(const Image &im) {
  need(im.pixels.size() == image_size(im.width, im.height),
       "RGB image storage size mismatch");
}
F4 rgba(const Color &c) {
  Eigen::Vector4d v = c;
  if (v.maxCoeff() > 1.)
    v /= 255.;
  if (c.rgb_only)
    v[3] = 1.;
  need(v.allFinite(), "nonfinite color");
  return v.cwiseMax(0.).cwiseMin(1.).cast<float>();
}
Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor> rgba(const Matrix &c,
                                                              int n) {
  need((c.cols() == 3 || c.cols() == 4) && (c.rows() == n || c.rows() == 1),
       "color array shape mismatch");
  need(c.allFinite(), "nonfinite color array");
  const double scale = c.size() && c.maxCoeff() > 1. ? 255. : 1.;
  Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor> out(n, 4);
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < 4; ++j)
      out(i, j) =
          j == 3 && c.cols() == 3
              ? 1.f
              : float(std::clamp(c(c.rows() == 1 ? 0 : i, j) / scale, 0., 1.));
  return out;
}
float dot(const F3 &a, const F3 &b) {
  return (a[0] * b[0] + a[1] * b[1]) + a[2] * b[2];
}
F3 unit(const F3 &v) { return v / std::max(std::sqrt(dot(v, v)), 1e-20f); }
Mesh sphere(int subdivisions) {
  need(subdivisions >= 0 && subdivisions <= 7,
       "sphere subdivisions must be in 0..7");
  const double a = .5257311121191336, b = .85065080835204;
  std::vector<V3> v{{-a, b, 0}, {a, b, 0}, {-a, -b, 0}, {a, -b, 0},
                    {0, -a, b}, {0, a, b}, {0, -a, -b}, {0, a, -b},
                    {b, 0, -a}, {b, 0, a}, {-b, 0, -a}, {-b, 0, a}};
  std::vector<Eigen::Vector3i> f{
      {0, 11, 5}, {0, 5, 1},  {0, 1, 7},   {0, 7, 10}, {0, 10, 11},
      {1, 5, 9},  {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
      {3, 9, 4},  {3, 4, 2},  {3, 2, 6},   {3, 6, 8},  {3, 8, 9},
      {4, 9, 5},  {2, 4, 11}, {6, 2, 10},  {8, 6, 7},  {9, 8, 1}};
  for (int s = 0; s < subdivisions; ++s) {
    std::map<std::pair<int, int>, int> edges;
    for (const auto &t : f)
      for (int j = 0; j < 3; ++j)
        edges.emplace(std::minmax(t[j], t[(j + 1) % 3]), 0);
    for (auto &[e, i] : edges) {
      i = int(v.size());
      v.push_back(.5 * (v[e.first] + v[e.second]));
    }
    std::vector<Eigen::Vector3i> next;
    next.reserve(4 * f.size());
    for (const auto &t : f) {
      int x = edges.at(std::minmax(t[0], t[1])),
          y = edges.at(std::minmax(t[1], t[2])),
          z = edges.at(std::minmax(t[2], t[0]));
      next.insert(next.end(),
                  {{t[0], x, z}, {x, t[1], y}, {z, y, t[2]}, {x, y, z}});
    }
    f = std::move(next);
    for (auto &p : v) {
      double len = p.norm();
      p += (p / len) * (1. - len);
    }
  }
  Mesh out;
  out.vertices.resize(v.size(), 3);
  out.faces.resize(f.size(), 3);
  for (size_t i = 0; i < v.size(); ++i)
    out.vertices.row(i) = v[i].transpose();
  for (size_t i = 0; i < f.size(); ++i)
    out.faces.row(i) = f[i].transpose();
  return out;
}
Mesh cylinders(const Matrix &starts, const Matrix &ends, double radius,
               int sections, bool cone = false) {
  std::vector<V3> v;
  std::vector<Eigen::Vector3i> f;
  for (int i = 0; i < starts.rows(); ++i) {
    V3 start = starts.row(i), end = ends.row(i), axis = end - start;
    double length = axis.norm();
    if (length <= 1e-12)
      continue;
    V3 z = axis / length,
       helper = std::abs(z.x()) < .9 ? V3::UnitX() : V3::UnitY(),
       x = z.cross(helper).normalized(), y = z.cross(x);
    int offset = v.size();
    for (int k = 0; k < 2; ++k)
      for (int j = 0; j < sections; ++j) {
        double angle = 2 * pi * j / sections;
        V3 ring = radius * (std::cos(angle) * x + std::sin(angle) * y);
        v.push_back(k ? (cone ? end : V3(end + ring)) : V3(start + ring));
      }
    v.push_back(start);
    v.push_back(end);
    for (int group = 0; group < 4; ++group)
      for (int j = 0; j < sections; ++j) {
        int n = (j + 1) % sections;
        Eigen::Vector3i t;
        if (group == 0)
          t = {j, n, sections + n};
        else if (group == 1)
          t = {j, sections + n, sections + j};
        else if (group == 2)
          t = {2 * sections, n, j};
        else
          t = {2 * sections + 1, sections + j, sections + n};
        f.push_back((t.array() + offset).matrix());
      }
  }
  Mesh out;
  out.vertices.resize(v.size(), 3);
  out.faces.resize(f.size(), 3);
  for (size_t i = 0; i < v.size(); ++i)
    out.vertices.row(i) = v[i].transpose();
  for (size_t i = 0; i < f.size(); ++i)
    out.faces.row(i) = f[i].transpose();
  return out;
}
} // namespace
Eigen::Vector3d Camera::forward() const { return rotation.row(2).transpose(); }
double Camera::focal(int height) const {
  need(std::isfinite(fov_y) && fov_y > 0 && fov_y < 180,
       "invalid camera field of view");
  return .5 * height / std::tan(fov_y * pi / 360.);
}
Matrix Camera::project(const Matrix &p, int width, int height) const {
  points(p);
  Matrix out(p.rows(), 2);
  double f = focal(height);
  for (int i = 0; i < p.rows(); ++i) {
    V3 cam = rotation * (p.row(i).transpose() - position);
    out(i, 0) = f * cam.x() / cam.z() + .5 * width;
    out(i, 1) = f * cam.y() / cam.z() + .5 * height;
  }
  return out;
}
Camera look_at(const V3 &eye, const V3 &target, const V3 &up, double fov_y,
               double near) {
  need(eye.allFinite() && target.allFinite() && up.allFinite(),
       "nonfinite camera vectors");
  V3 forward = target - eye;
  need(forward.norm() >= 1e-12, "eye and target coincide");
  forward.normalize();
  V3 right = forward.cross(up);
  if (right.norm() < 1e-8 * std::max(up.norm(), 1e-12)) {
    Eigen::Index i;
    forward.cwiseAbs().minCoeff(&i);
    right = forward.cross(V3::Unit(i));
  }
  right.normalize();
  Camera c;
  c.rotation.row(0) = right.transpose();
  c.rotation.row(1) = forward.cross(right).transpose();
  c.rotation.row(2) = forward.transpose();
  c.position = eye;
  c.fov_y = fov_y;
  c.near = near;
  return c;
}
std::pair<V3, double> bounding_sphere(const Matrix &p) {
  points(p);
  need(p.rows() > 0, "no points to bound");
  V3 c = .5 * (p.colwise().minCoeff() + p.colwise().maxCoeff()).transpose();
  double r = 0;
  for (int i = 0; i < p.rows(); ++i)
    r = std::max(r, (p.row(i).transpose() - c).norm());
  return {c, std::max(r, 1e-6)};
}
Camera frame_points(const Matrix &p, const V3 &dir, const V3 &up, double fov_y,
                    double aspect, double margin) {
  auto [c, r] = bounding_sphere(p);
  need(dir.allFinite() && dir.norm() > 0 && aspect > 0 && margin > 0,
       "invalid framing parameters");
  double hy = fov_y * pi / 360., hx = std::atan(std::tan(hy) * aspect),
         d = margin * r / std::sin(std::min(hx, hy));
  return look_at(c - d * dir.normalized(), c, up, fov_y,
                 std::max(1e-4, .01 * (d - margin * r)));
}
Scene::Scene(Color bg, double a, double d, std::optional<V3> light)
    : background_(rgba(bg).head<3>()), ambient_(a), diffuse_(d),
      light_dir_(light) {
  need(std::isfinite(a) && std::isfinite(d), "invalid lighting coefficients");
  if (light)
    need(light->allFinite() && light->norm() > 0, "invalid light direction");
}
void Scene::clear() { meshes_.clear(); }
size_t Scene::num_meshes() const { return meshes_.size(); }
size_t Scene::num_faces() const {
  size_t n = 0;
  for (const auto &m : meshes_)
    n += m.faces.rows();
  return n;
}
Matrix Scene::vertices() const {
  size_t n = 0;
  for (const auto &m : meshes_)
    n += m.vertices.rows();
  Matrix out(n, 3);
  size_t i = 0;
  for (const auto &m : meshes_) {
    out.middleRows(i, m.vertices.rows()) = m.vertices.cast<double>();
    i += m.vertices.rows();
  }
  return out;
}
void Scene::update_vertices(size_t i, const Matrix &v) {
  points(v);
  auto &m = meshes_.at(i);
  need(v.rows() == m.vertices.rows(), "updated vertex count mismatch");
  m.vertices = v.cast<float>();
}
Scene &Scene::add_mesh(const Matrix &v, const Faces &f, Color color,
                       const std::optional<Matrix> &colors, bool smooth) {
  points(v);
  need(f.cols() == 3, "faces must be N x 3");
  if (f.size())
    need(f.minCoeff() >= 0 && f.maxCoeff() < v.rows(),
         "face indices out of range");
  StoredMesh m;
  m.vertices = v.cast<float>();
  m.faces = f;
  m.smooth = smooth;
  if (colors)
    m.colors = rgba(*colors, v.rows());
  else {
    m.colors.resize(v.rows(), 4);
    m.colors.rowwise() = rgba(color).transpose();
  }
  meshes_.push_back(std::move(m));
  return *this;
}
Scene &Scene::add_mesh(const Mesh &m, Color c, bool smooth) {
  return add_mesh(m.vertices, m.faces, c, {}, smooth);
}
Scene &Scene::add_trimesh(const Mesh &m, Color c, bool smooth) {
  return add_mesh(m, c, smooth);
}
Scene &Scene::add_spheres(const Matrix &c, double r, Color color, int sub) {
  Matrix colors(1, 4);
  colors.row(0) = rgba(color).cast<double>().transpose();
  return add_spheres(c, Eigen::VectorXd::Constant(c.rows(), r), colors, sub);
}
Scene &Scene::add_spheres(const Matrix &c, const Eigen::VectorXd &r,
                          const Matrix &colors, int sub) {
  points(c);
  if (!c.rows())
    return *this;
  need(r.size() == c.rows() && r.allFinite(), "sphere radius count mismatch");
  auto unit_mesh = sphere(sub);
  auto cols = rgba(colors, c.rows());
  int nv = unit_mesh.vertices.rows(), nf = unit_mesh.faces.rows();
  Mesh m;
  m.vertices.resize(c.rows() * nv, 3);
  m.faces.resize(c.rows() * nf, 3);
  Matrix vc(c.rows() * nv, 4);
  for (int i = 0; i < c.rows(); ++i) {
    m.vertices.middleRows(i * nv, nv) =
        (unit_mesh.vertices * r[i]).rowwise() + c.row(i);
    m.faces.middleRows(i * nf, nf) =
        (unit_mesh.faces.array() + i * nv).matrix();
    vc.middleRows(i * nv, nv).rowwise() = cols.row(i).cast<double>();
  }
  return add_mesh(m.vertices, m.faces, Color(1, 1, 1), vc, true);
}
Scene &Scene::add_segments(const Matrix &a, const Matrix &b, double radius,
                           Color color, int sections, bool head) {
  points(a);
  points(b);
  need(a.rows() == b.rows(), "segment endpoints differ in shape");
  need(sections >= 3 && std::isfinite(radius),
       "invalid segment radius/sections");
  if (!a.rows())
    return *this;
  Matrix ends = b;
  if (head)
    for (int i = 0; i < a.rows(); ++i) {
      V3 axis = b.row(i) - a.row(i);
      double len = axis.norm();
      ends.row(i) -=
          (axis / std::max(len, 1e-12) * std::min(6 * radius, .5 * len))
              .transpose();
    }
  auto shaft = cylinders(a, ends, radius, sections);
  if (shaft.faces.rows())
    add_mesh(shaft, color, false);
  if (head) {
    auto cone = cylinders(ends, b, 2.5 * radius, sections, true);
    if (cone.faces.rows())
      add_mesh(cone, color, false);
  }
  return *this;
}

std::vector<float> Scene::render_tensor(const Camera &camera, int width,
                                        int height) const {
  size_t size = image_size(width, height);
  std::vector<float> out(size);
  for (size_t i = 0; i < size; i += 3)
    for (int k = 0; k < 3; ++k)
      out[i + k] = background_[k];
  if (!num_faces())
    return out;
  need(camera.position.allFinite() && camera.rotation.allFinite() &&
           std::isfinite(camera.near) && camera.near >= 0,
       "invalid camera");
  struct Vertex {
    F3 p, n = F3::Zero(), cam;
    F4 color;
    Eigen::Vector2f screen;
  };
  struct Face {
    Eigen::Vector3i v;
    F3 n;
    Eigen::Matrix3f coeff = Eigen::Matrix3f::Zero();
    bool smooth = false, valid = false, opaque = false;
  };
  std::vector<Vertex> verts;
  std::vector<Face> faces;
  faces.reserve(num_faces());
  size_t vertex_count = 0;
  for (const auto &m : meshes_)
    vertex_count += m.vertices.rows();
  const Eigen::Matrix3f rotation = camera.rotation.cast<float>();
  const F3 eye = camera.position.cast<float>();
  const float focal = float(camera.focal(height));
  for (const auto &m : meshes_) {
    int offset = verts.size();
    for (int i = 0; i < m.vertices.rows(); ++i) {
      Vertex v;
      v.p = m.vertices.row(i);
      v.color = m.colors.row(i);
      F3 delta = v.p - eye; // Match the pinned Torch 2.15 / MKL 2024.2 CPU Nx3
                            // product profile:
      // <=10 rows sum products in order (0+2)+1; larger products accumulate
      // 0,1,2 with FMA. This is intentionally separate from elementwise math.
      // Verified against 600 oracle matrices across the dispatch boundary.
      for (int j = 0; j < 3; ++j) {
        if (vertex_count <= 10)
          v.cam[j] = (delta[0] * rotation(j, 0) + delta[2] * rotation(j, 2)) +
                     delta[1] * rotation(j, 1);
        else {
          float sum = 0.f;
          for (int k = 0; k < 3; ++k)
            sum = std::fma(delta[k], rotation(j, k), sum);
          v.cam[j] = sum;
        }
      }
      v.screen = {focal * v.cam.x() / v.cam.z() + .5f * width,
                  focal * v.cam.y() / v.cam.z() + .5f * height};
      verts.push_back(v);
    }
    for (int i = 0; i < m.faces.rows(); ++i) {
      Face f;
      f.v = (m.faces.row(i).array() + offset).matrix().transpose();
      f.smooth = m.smooth;
      f.n = (verts[f.v[1]].p - verts[f.v[0]].p)
                .cross(verts[f.v[2]].p - verts[f.v[0]].p);
      for (int j = 0; j < 3; ++j)
        verts[f.v[j]].n += f.n;
      faces.push_back(f);
    }
  }
  for (auto &v : verts)
    v.n = unit(v.n);
  for (auto &f : faces) {
    f.n = unit(f.n);
    float area = 0;
    for (int k = 0; k < 3; ++k) {
      const auto &a = verts[f.v[(k + 1) % 3]].screen;
      const auto &b = verts[f.v[(k + 2) % 3]].screen;
      f.coeff.row(k) << a.y() - b.y(), b.x() - a.x(),
          a.x() * b.y() - b.x() * a.y();
      area += f.coeff(k, 2);
    }
    f.valid = std::isfinite(area) && std::abs(area) > 1e-9f;
    f.opaque = true;
    for (int k = 0; k < 3; ++k) {
      f.valid = f.valid && verts[f.v[k]].cam.z() > float(camera.near);
      f.opaque = f.opaque && verts[f.v[k]].color[3] >= 1.f - 1e-6f;
    }
    if (f.valid)
      f.coeff /= area;
  }
  constexpr uint64_t empty = uint64_t(std::numeric_limits<int64_t>::max());
  std::vector<uint64_t> opaque(size / 3, empty), transparent(size / 3, empty);
  auto bary = [](const Face &f, float x, float y) {
    F3 b;
    for (int k = 0; k < 3; ++k)
      b[k] = (f.coeff(k, 0) * x + f.coeff(k, 1) * y) + f.coeff(k, 2);
    return b;
  };
  for (size_t id = 0; id < faces.size(); ++id) {
    const auto &f = faces[id];
    if (!f.valid)
      continue;
    Eigen::Vector2f lo = verts[f.v[0]].screen, hi = lo;
    for (int k = 1; k < 3; ++k) {
      lo = lo.cwiseMin(verts[f.v[k]].screen);
      hi = hi.cwiseMax(verts[f.v[k]].screen);
    }
    if (!lo.allFinite() || !hi.allFinite())
      continue;
    float lx = std::max(0.f, std::ceil(lo.x() - .5f)),
          ly = std::max(0.f, std::ceil(lo.y() - .5f)),
          hx = std::min(float(width - 1), std::floor(hi.x() - .5f)),
          hy = std::min(float(height - 1), std::floor(hi.y() - .5f));
    if (lx > hx || ly > hy)
      continue;
    F3 inv;
    for (int k = 0; k < 3; ++k)
      inv[k] = 1.f / verts[f.v[k]].cam.z();
    auto &buffer = f.opaque ? opaque : transparent;
    for (int y = int(ly); y <= int(hy); ++y)
      for (int x = int(lx); x <= int(hx); ++x) {
        F3 b = bary(f, x + .5f, y + .5f);
        if (b.minCoeff() < -1e-6f)
          continue;
        float depth = 1.f / dot(b, inv);
        if (!(depth > 0))
          continue;
        uint64_t key = (uint64_t(std::bit_cast<uint32_t>(depth)) << 32) | id;
        auto &old = buffer[size_t(y) * width + x];
        old = std::min(old, key);
      }
  }
  auto shade = [&](size_t pixel, uint64_t key) {
    const auto &f = faces[key & 0xffffffffu];
    F3 w = bary(f, float(pixel % width) + .5f, float(pixel / width) + .5f);
    for (int k = 0; k < 3; ++k)
      w[k] /= verts[f.v[k]].cam.z();
    w /= ((w[0] + w[1]) + w[2]);
    F4 color = F4::Zero();
    F3 point = F3::Zero(), n = F3::Zero();
    for (int k = 0; k < 3; ++k) {
      const auto &v = verts[f.v[k]];
      color += w[k] * v.color;
      point += w[k] * v.p;
      n += w[k] * v.n;
    }
    if (!f.smooth)
      n = f.n;
    n = unit(n);
    F3 to_eye = eye - point;
    if (dot(f.n, to_eye) < 0)
      n = -n;
    F3 light = light_dir_ ? unit(light_dir_->cast<float>()) : unit(to_eye);
    float brightness =
        float(ambient_) + float(diffuse_) * std::max(0.f, dot(n, light));
    color.head<3>() *= brightness;
    return color;
  };
  for (size_t i = 0; i < size / 3; ++i) {
    if (opaque[i] != empty) {
      F4 c = shade(i, opaque[i]);
      for (int k = 0; k < 3; ++k)
        out[3 * i + k] = c[k];
    }
    if (transparent[i] != empty && (transparent[i] >> 32) < (opaque[i] >> 32)) {
      F4 c = shade(i, transparent[i]);
      for (int k = 0; k < 3; ++k)
        out[3 * i + k] = c[3] * c[k] + (1.f - c[3]) * out[3 * i + k];
    }
  }
  return out;
}
Image Scene::render(const Camera &camera, int width, int height,
                    int ssaa) const {
  ssaa = std::max(1, ssaa);
  need(width > 0 && height > 0 &&
           width <= std::numeric_limits<int>::max() / ssaa &&
           height <= std::numeric_limits<int>::max() / ssaa,
       "supersampled dimensions overflow");
  auto rgb = render_tensor(camera, width * ssaa, height * ssaa);
  Image out{width, height, std::vector<uint8_t>(image_size(width, height))};
  for (int y = 0; y < height; ++y)
    for (int x = 0; x < width; ++x)
      for (int k = 0; k < 3; ++k) {
        float value = 0;
        for (int dy = 0; dy < ssaa; ++dy)
          for (int dx = 0; dx < ssaa; ++dx)
            value +=
                rgb[(size_t(y * ssaa + dy) * (width * ssaa) + x * ssaa + dx) *
                        3 +
                    k];
        value /= float(ssaa) * ssaa;
        out.pixels[(size_t(y) * width + x) * 3 + k] =
            uint8_t(std::clamp(value, 0.f, 1.f) * 255.f + .5f);
      }
  return out;
}


namespace {
using detail::font_data;
using detail::Glyph;
using detail::glyph;
std::vector<uint32_t> utf8(const std::string &s) {
  std::vector<uint32_t> out;
  for (size_t i = 0; i < s.size();) {
    uint32_t c = uint8_t(s[i++]);
    if (c < 128) {
      out.push_back(c);
      continue;
    }
    int n = c >= 0xf0 ? 3 : c >= 0xe0 ? 2 : c >= 0xc0 ? 1 : 0;
    need(n && i + n <= s.size(), "invalid UTF-8 text");
    c &= (1u << (6 - n)) - 1;
    for (int j = 0; j < n; ++j) {
      uint8_t b = s[i++];
      need((b & 0xc0) == 0x80, "invalid UTF-8 text");
      c = (c << 6) | (b & 63);
    }
    need(c <= 0x10ffff && !(c >= 0xd800 && c <= 0xdfff),
         "invalid Unicode scalar");
    out.push_back(c);
  }
  return out;
}
struct TextLayout {
  struct Item {
    const Glyph *g;
    int x, y;
    double scale;
  };
  std::vector<Item> items;
  int left = 0, top = 0, right = 0, bottom = 0;
};
TextLayout layout(const std::string &s, int size) {
  TextLayout out;
  need(size > 0 && size <= 4096, "font size must be in 1..4096");
  const auto &data = font_data();
  int source = 14;
  for (int i = 1; i < int(data.sizes.size()); ++i)
    if (!data.sizes[i].empty() && std::abs(i - size) < std::abs(source - size))
      source = i;
  double scale = double(size) / source;
  auto scaled = [&](int v) { return int(std::lround(v * scale)); };
  const int spacing =
      scaled(glyph('A', source).y + glyph('A', source).height) + 4;
  int x = 0, y = 0, left = 0, top = 0, right = 0, bottom = 0;
  bool line_has_glyph = false, have_line = false;
  auto flush = [&]() {
    if (!have_line) {
      out.left = left;
      out.top = y + top;
      out.right = right;
      out.bottom = y + bottom;
      have_line = true;
    } else {
      out.left = std::min(out.left, left);
      out.top = std::min(out.top, y + top);
      out.right = std::max(out.right, right);
      out.bottom = std::max(out.bottom, y + bottom);
    }
  };
  // Empty lines participate in Pillow's multiline bounding box, including a
  // trailing newline. Spacing is the A bounding-box bottom plus four pixels.
  for (auto c : utf8(s)) {
    if (c == '\n') {
      flush();
      x = 0;
      y += spacing;
      left = top = right = bottom = 0;
      line_has_glyph = false;
      continue;
    }
    const auto &g = glyph(c, source);
    out.items.push_back({&g, x, y, scale});
    int l = x + scaled(g.x), t = scaled(g.y),
        r = std::max(x + scaled(g.advance), l + scaled(g.width)),
        b = t + scaled(g.height);
    if (!line_has_glyph) {
      left = std::min(0, l);
      top = t;
      right = r;
      bottom = b;
      line_has_glyph = true;
    } else {
      left = std::min(left, l);
      top = std::min(top, t);
      right = std::max(right, r);
      bottom = std::max(bottom, b);
    }
    x += scaled(g.advance);
  }
  flush();
  return out;
}
void paint(Image &image, const TextLayout &text, int x, int y, RGB color) {
  const auto &font = font_data();
  std::vector<uint8_t> mask(size_t(image.width) * image.height, 0);
  for (const auto &item : text.items) {
    const auto &g = *item.g;
    int height = std::lround(g.height * item.scale),
        width = std::lround(g.width * item.scale);
    for (int row = 0; row < height; ++row) {
      int py = y + item.y + int(std::lround(g.y * item.scale)) + row;
      if (py < 0 || py >= image.height)
        continue;
      for (int col = 0; col < width; ++col) {
        int px = x + item.x + int(std::lround(g.x * item.scale)) + col;
        if (px < 0 || px >= image.width)
          continue;
        auto &a = mask[size_t(py) * image.width + px];
        a = uint8_t(std::min(
            255,
            int(a) + font.bytes[g.offset +
                                size_t(std::min(g.height - 1,
                                                int(row / item.scale))) *
                                    g.width +
                                std::min(g.width - 1, int(col / item.scale))]));
      }
    }
  }
  for (size_t i = 0; i < mask.size(); ++i)
    if (mask[i])
      for (int k = 0; k < 3; ++k) {
        unsigned v = unsigned(image.pixels[3 * i + k]) * (255 - mask[i]) +
                     unsigned(color[k]) * mask[i] + 128;
        image.pixels[3 * i + k] = uint8_t(((v >> 8) + v) >> 8);
      }
}
} // namespace
Image draw_text(const Image &image, const std::string &text,
                std::array<int, 2> xy, RGB color, int size) {
  image_check(image);
  Image out = image;
  paint(out, layout(text, size), xy[0], xy[1], color);
  return out;
}
Image compose_panels(const std::vector<Image> &images,
                     const std::optional<std::vector<std::string>> &titles,
                     std::optional<int> ncols, int title_height, int gap,
                     RGB background, RGB color, int size) {
  need(!images.empty(), "no panels to compose");
  need(!titles || titles->size() == images.size(),
       "titles and images differ in length");
  need(gap >= 0, "negative panel gap");
  int strip = 0;
  if (titles && title_height > 0)
    for (const auto &t : *titles)
      if (!t.empty())
        strip = title_height;
  int cols = ncols ? std::max(1, *ncols) : int(images.size()),
      rows = (images.size() + cols - 1) / cols, cw = 0, ch = 0;
  for (const auto &im : images) {
    image_check(im);
    cw = std::max(cw, im.width);
    ch = std::max(ch, im.height);
  }
  int64_t w = int64_t(gap) + int64_t(cols) * (int64_t(cw) + gap),
          h = int64_t(gap) + int64_t(rows) * (int64_t(strip) + ch + gap);
  need(w <= std::numeric_limits<int>::max() &&
           h <= std::numeric_limits<int>::max(),
       "panel dimensions overflow");
  Image out{int(w), int(h), std::vector<uint8_t>(image_size(w, h))};
  for (size_t i = 0; i < out.pixels.size(); ++i)
    out.pixels[i] = background[i % 3];
  for (size_t i = 0; i < images.size(); ++i) {
    const auto &im = images[i];
    int x = gap + (i % cols) * (cw + gap),
        y = gap + (i / cols) * (strip + ch + gap);
    if (strip && !(*titles)[i].empty()) {
      auto text = layout((*titles)[i], size);
      int tx = x + std::max(0, (im.width - (text.right - text.left)) / 2),
          ty = y + std::max(0, (strip - (text.bottom - text.top)) / 2) -
               text.top;
      paint(out, text, tx, ty, color);
    }
    for (int row = 0; row < im.height; ++row)
      std::copy_n(
          im.pixels.begin() + size_t(row) * im.width * 3, size_t(im.width) * 3,
          out.pixels.begin() + (size_t(y + strip + row) * out.width + x) * 3);
  }
  return out;
}
} // namespace htmr::emr::vis
