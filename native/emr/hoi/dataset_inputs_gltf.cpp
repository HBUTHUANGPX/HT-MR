#include "dataset_inputs_gltf.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <bit>
#include <cmath>
#include <fstream>
#include <functional>
#include <nlohmann/json.hpp>
#include <set>
namespace htmr::emr::hoi {
namespace {
using Json = nlohmann::json;
using Q = Eigen::Vector4d;
void require(bool b, const char *s) {
  if (!b)
    throw std::invalid_argument(s);
}
uint64_t little(const std::vector<unsigned char> &b, size_t off, size_t n) {
  require(off <= b.size() && n <= b.size() - off, "GLB binary range");
  uint64_t x = 0;
  for (size_t k = 0; k < n; ++k)
    x |= uint64_t(b[off + k]) << (8 * k);
  return x;
}
size_t checked_add(size_t a, size_t b) {
  require(b <= SIZE_MAX - a, "GLB size overflow");
  return a + b;
}
size_t checked_mul(size_t a, size_t b) {
  require(!a || b <= SIZE_MAX / a, "GLB size overflow");
  return a * b;
}
Q normalized(Q q) {
  double n = detail::scipy_norm4(q[0], q[1], q[2], q[3]);
  require(std::isfinite(n) && n > 0, "GLB invalid quaternion");
  return q / n;
}
Mat3 qmatrix(const Q &q) {
  double x = q[0], y = q[1], z = q[2], w = q[3];
  double x2 = x * x, y2 = y * y, z2 = z * z, w2 = w * w, xy = x * y, zw = z * w,
         xz = x * z, yw = y * w, yz = y * z, xw = x * w;
  Mat3 r;
  r << x2 - y2 - z2 + w2, 2 * (xy - zw), 2 * (xz + yw), 2 * (xy + zw),
      -x2 + y2 - z2 + w2, 2 * (yz - xw), 2 * (xz - yw), 2 * (yz + xw),
      -x2 - y2 + z2 + w2;
  return r;
}
Q product(const Q &p, const Q &q) {
  Q r; // SciPy quaternion composition, then Rotation constructor normalization.
  r[0] = p[3] * q[0] + q[3] * p[0] + (p[1] * q[2] - p[2] * q[1]);
  r[1] = p[3] * q[1] + q[3] * p[1] + (p[2] * q[0] - p[0] * q[2]);
  r[2] = p[3] * q[2] + q[3] * p[2] + (p[0] * q[1] - p[1] * q[0]);
  r[3] = ((p[3] * q[3] - p[0] * q[0]) - p[1] * q[1]) - p[2] * q[2];
  return normalized(r);
}
Vec3 rotvec(Q q) {
  if (q[3] < 0 ||
      (q[3] == 0 &&
       (q[0] < 0 || (q[0] == 0 && (q[1] < 0 || (q[1] == 0 && q[2] < 0))))))
    q = -q;
  double angle = 2 * std::atan2(detail::scipy_norm3(q[0], q[1], q[2]), q[3]);
  double a2 = angle * angle;
  double s = angle <= 1e-3 ? 2. + a2 / 12. + 7. * a2 * a2 / 2880.
                           : angle / std::sin(angle / 2);
  return s * q.head<3>();
}
Q from_rotvec(const Vec3 &v) {
  double a = detail::scipy_norm3(v[0], v[1], v[2]), a2 = a * a;
  double s = a <= 1e-3 ? .5 - a2 / 48. + a2 * a2 / 3840. : std::sin(a / 2) / a;
  return {s * v[0], s * v[1], s * v[2], std::cos(a / 2)};
}
Pose multiply(const Pose &a, const Pose &b) {
  Pose r;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) {
      double s = 0;
      for (int k = 0; k < 4; ++k)
        s = std::fma(a(i, k), b(k, j), s);
      r(i, j) = s;
    }
  return r;
}
struct Channel {
  size_t node;
  std::string path, interpolation;
  std::vector<double> times;
  ManoMatrix values;
  std::vector<Q> quats;
  std::vector<Vec3> vectors;
};
} // namespace
struct DatasetGlbScene::Impl {
  Json json;
  std::vector<unsigned char> bin;
  std::vector<DatasetGlbNode> nodes;
  std::vector<DatasetGlbTrs> rest;
  std::vector<int> order;
  std::vector<Channel> channels;
  ManoMatrix accessor(size_t index) const {
    const auto &a = json.at("accessors").at(index);
    int type = a.at("componentType");
    size_t bytes = 0;
    switch (type) {
    case 5120:
    case 5121:
      bytes = 1;
      break;
    case 5122:
    case 5123:
      bytes = 2;
      break;
    case 5125:
    case 5126:
      bytes = 4;
      break;
    default:
      throw std::invalid_argument("GLB component type");
    }
    static const std::map<std::string, size_t> widths = {
        {"SCALAR", 1}, {"VEC2", 2}, {"VEC3", 3}, {"VEC4", 4},
        {"MAT2", 4},   {"MAT3", 9}, {"MAT4", 16}};
    size_t width = widths.at(a.at("type").get<std::string>()),
           count = a.at("count").get<size_t>();
    require(count <= size_t(PTRDIFF_MAX) / width, "GLB accessor dimensions");
    require(!a.contains("sparse") || a.at("sparse").empty(),
            "GLB sparse accessors unsupported");
    if (!a.contains("bufferView"))
      return ManoMatrix::Zero(count, width);
    const auto &v = json.at("bufferViews").at(a.at("bufferView").get<size_t>());
    require(v.value("buffer", 0) == 0, "GLB external buffer unsupported");
    size_t rowbytes = checked_mul(bytes, width),
           stride = v.value("byteStride", size_t(0));
    if (!stride)
      stride = rowbytes;
    require(stride >= rowbytes, "GLB byte stride too small");
    size_t voff = v.value("byteOffset", size_t(0)),
           aoff = a.value("byteOffset", size_t(0)),
           start = checked_add(voff, aoff);
    size_t length =
        count ? checked_add(checked_mul(count - 1, stride), rowbytes) : 0;
    require(voff <= bin.size() &&
                v.at("byteLength").get<size_t>() <= bin.size() - voff,
            "GLB buffer view bounds");
    require(aoff <= v.at("byteLength").get<size_t>() &&
                length <= v.at("byteLength").get<size_t>() - aoff,
            "GLB accessor view bounds");
    ManoMatrix out(count, width);
    bool norm = a.value("normalized", false);
    for (size_t i = 0; i < count; ++i)
      for (size_t j = 0; j < width; ++j) {
        auto x = little(bin, start + i * stride + j * bytes, bytes);
        double value = 0;
        switch (type) {
        case 5120:
          value = std::bit_cast<int8_t>(uint8_t(x));
          break;
        case 5121:
          value = norm ? double(x) / 255. : double(x);
          break;
        case 5122:
          value = std::bit_cast<int16_t>(uint16_t(x));
          break;
        case 5123:
          value = norm ? double(x) / 65535. : double(x);
          break;
        case 5125:
          value = norm ? double(x) / 4294967295. : double(x);
          break;
        case 5126:
          value = std::bit_cast<float>(uint32_t(x));
          break;
        }
        out(i, j) = value;
      }
    return out;
  }
};
DatasetGlbScene::DatasetGlbScene(const std::filesystem::path &path) {
  auto p = std::make_shared<Impl>();
  std::ifstream f(path, std::ios::binary);
  require(bool(f), "GLB cannot open");
  std::vector<unsigned char> b((std::istreambuf_iterator<char>(f)), {});
  require(b.size() >= 12 && little(b, 0, 4) == 0x46546c67 &&
              little(b, 4, 4) == 2,
          "not a GLB2 file");
  require(little(b, 8, 4) == b.size(), "GLB length mismatch");
  bool js = false, bin = false;
  for (size_t off = 12; off < b.size();) {
    require(b.size() - off >= 8, "GLB truncated chunk header");
    size_t n = little(b, off, 4);
    auto type = little(b, off + 4, 4);
    off += 8;
    require(n <= b.size() - off, "GLB truncated chunk");
    if (type == 0x4e4f534a) {
      require(!js, "GLB duplicate JSON");
      p->json = Json::parse(b.begin() + off, b.begin() + off + n);
      js = true;
    } else if (type == 0x004e4942 && !bin) {
      p->bin.assign(b.begin() + off, b.begin() + off + n);
      bin = true;
    }
    off += n;
  }
  require(js, "GLB missing JSON");
  auto nd = p->json.value("nodes", Json::array());
  size_t N = nd.size();
  p->nodes.resize(N);
  p->rest.resize(N);
  for (size_t i = 0; i < N; ++i) {
    auto &node = p->nodes[i];
    node.name = nd[i].value("name", "node" + std::to_string(i));
    node.mesh = nd[i].value("mesh", -1);
    node.skin = nd[i].value("skin", -1);
    for (auto child : nd[i].value("children", Json::array())) {
      size_t c = child.get<size_t>();
      require(c < N && p->nodes[c].parent < 0, "GLB invalid/multiple parent");
      p->nodes[c].parent = int(i);
    }
    auto &r = p->rest[i];
    r.translation = Vec3::Zero();
    r.scale = Vec3::Ones();
    r.quaternion_xyzw = {0, 0, 0, 1};
    if (nd[i].contains("matrix")) {
      auto a = nd[i].at("matrix").get<std::vector<double>>();
      require(a.size() == 16, "GLB node matrix shape");
      Mat3 rot;
      for (int c = 0; c < 3; ++c) {
        r.scale[c] = detail::scipy_norm3(a[c * 4], a[c * 4 + 1], a[c * 4 + 2]);
        require(r.scale[c] > 0, "GLB zero scale matrix");
        for (int k = 0; k < 3; ++k)
          rot(k, c) = a[c * 4 + k] / r.scale[c];
        r.translation[c] = a[12 + c];
      }
      auto q = scipy_orthogonal_quaternion(rot);
      r.quaternion_xyzw = {q[1], q[2], q[3], q[0]};
    } else {
      auto t = nd[i].value("translation", std::vector<double>{0, 0, 0}),
           s = nd[i].value("scale", std::vector<double>{1, 1, 1}),
           q = nd[i].value("rotation", std::vector<double>{0, 0, 0, 1});
      require(t.size() == 3 && s.size() == 3 && q.size() == 4,
              "GLB node TRS shape");
      r.translation = Eigen::Map<Vec3>(t.data());
      r.scale = Eigen::Map<Vec3>(s.data());
      r.quaternion_xyzw = Eigen::Map<Q>(q.data());
    }
    require(r.translation.allFinite() && r.scale.allFinite() &&
                r.quaternion_xyzw.allFinite(),
            "GLB nonfinite node");
    normalized(r.quaternion_xyzw);
  }
  std::vector<int> color(N);
  std::function<void(int)> visit = [&](int i) {
    require(color[i] != 1, "GLB cyclic hierarchy");
    if (color[i] == 2)
      return;
    color[i] = 1;
    if (p->nodes[i].parent >= 0)
      visit(p->nodes[i].parent);
    color[i] = 2;
    p->order.push_back(i);
  };
  for (size_t i = 0; i < N; ++i)
    visit(i);
  for (auto &anim : p->json.value("animations", Json::array()))
    for (auto &ch : anim.at("channels")) {
      auto target = ch.at("target");
      std::string path_ = target.at("path");
      if (!target.contains("node") ||
          (path_ != "translation" && path_ != "scale" && path_ != "rotation"))
        continue;
      auto smp = anim.at("samplers").at(ch.at("sampler").get<size_t>());
      Channel c;
      c.node = target.at("node");
      require(c.node < N, "GLB channel node range");
      c.path = path_;
      c.interpolation = smp.value("interpolation", "LINEAR");
      require(c.interpolation == "LINEAR" || c.interpolation == "STEP",
              "GLB interpolation unsupported");
      auto times = p->accessor(smp.at("input"));
      c.values = p->accessor(smp.at("output"));
      require(times.cols() == 1 && times.rows() > 0 && times.allFinite() &&
                  c.values.allFinite() && c.values.rows() == times.rows() &&
                  c.values.cols() == (path_ == "rotation" ? 4 : 3),
              "GLB channel dimensions/finite");
      for (int i = 0; i < times.rows(); ++i) {
        c.times.push_back(times(i, 0));
        if (i)
          require(c.times[i] > c.times[i - 1],
                  "GLB channel times not increasing");
      }
      if (path_ == "rotation" && c.interpolation == "LINEAR" &&
          times.rows() > 1) {
        for (int i = 0; i < c.values.rows(); ++i)
          c.quats.push_back(normalized(c.values.row(i).transpose()));
        for (size_t i = 0; i + 1 < c.quats.size(); ++i) {
          Q inverse = c.quats[i];
          inverse.head<3>() = -inverse.head<3>();
          c.vectors.push_back(rotvec(product(inverse, c.quats[i + 1])));
        }
      }
      p->channels.push_back(std::move(c));
    }
  impl_ = std::move(p);
}
const std::vector<DatasetGlbNode> &DatasetGlbScene::nodes() const {
  return impl_->nodes;
}
ManoMatrix DatasetGlbScene::accessor(size_t i) const {
  return impl_->accessor(i);
}
std::vector<double> DatasetGlbScene::key_times(std::optional<int> node) const {
  std::set<double> times;
  for (auto &c : impl_->channels)
    if (!node || int(c.node) == *node)
      times.insert(c.times.begin(), c.times.end());
  return {times.begin(), times.end()};
}
std::vector<std::vector<DatasetGlbTrs>>
DatasetGlbScene::local_trs(std::span<const double> times) const {
  std::vector<std::vector<DatasetGlbTrs>> out(times.size(), impl_->rest);
  for (size_t t = 0; t < times.size(); ++t) {
    require(std::isfinite(times[t]), "GLB nonfinite sample time");
    for (auto &c : impl_->channels) {
      double v = std::clamp(times[t], c.times.front(), c.times.back());
      size_t index = std::upper_bound(c.times.begin(), c.times.end(), v) -
                     c.times.begin() - 1;
      Eigen::VectorXd value;
      if (c.times.size() == 1 || c.interpolation == "STEP")
        value = c.values.row(index).transpose();
      else if (c.path ==
               "rotation") { // SciPy Slerp uses searchsorted(side=left), except
                             // first key.
        auto it = std::lower_bound(c.times.begin(), c.times.end(), v);
        size_t k = it == c.times.begin() ? 0 : size_t(it - c.times.begin() - 1);
        double alpha = (v - c.times[k]) / (c.times[k + 1] - c.times[k]);
        value = product(c.quats[k], from_rotvec(alpha * c.vectors[k]));
      } else if (index + 1 == c.times.size() || v == c.times[index])
        value = c.values.row(index).transpose();
      else {
        value.resize(c.values.cols());
        for (int j = 0; j < c.values.cols(); ++j) {
          double slope = (c.values(index + 1, j) - c.values(index, j)) /
                         (c.times[index + 1] - c.times[index]);
          value[j] = slope * (v - c.times[index]) + c.values(index, j);
        }
      }
      auto &r = out[t][c.node];
      if (c.path == "translation")
        r.translation = value;
      else if (c.path == "scale")
        r.scale = value;
      else
        r.quaternion_xyzw = value;
    }
  }
  return out;
}
DatasetGlbTransforms
DatasetGlbScene::global_transforms(std::span<const double> times) const {
  auto trs = local_trs(times);
  DatasetGlbTransforms out(times.size(), std::vector<Pose>(nodes().size()));
  for (size_t t = 0; t < times.size(); ++t)
    for (int i : impl_->order) {
      auto &r = trs[t][i];
      Pose local = Pose::Identity();
      auto R = qmatrix(normalized(r.quaternion_xyzw));
      for (int a = 0; a < 3; ++a) {
        local(a, 3) = r.translation[a];
        for (int b = 0; b < 3; ++b)
          local(a, b) = R(a, b) * r.scale[b];
      }
      out[t][i] = nodes()[i].parent < 0
                      ? local
                      : multiply(out[t][nodes()[i].parent], local);
    }
  return out;
}
DatasetGlbMesh DatasetGlbScene::mesh(size_t index) const {
  DatasetGlbMesh out;
  std::vector<std::array<int64_t, 4>> joints;
  std::vector<Q> weights;
  bool all = true;
  for (auto &prim : impl_->json.at("meshes").at(index).at("primitives")) {
    require(prim.value("mode", 4) == 4,
            "GLB only triangle-list meshes supported");
    auto a = prim.at("attributes");
    auto v = accessor(a.at("POSITION"));
    require(v.cols() == 3 && v.allFinite(), "GLB mesh positions");
    size_t base = out.mesh.vertices.size();
    for (int i = 0; i < v.rows(); ++i)
      out.mesh.vertices.push_back(v.row(i).transpose());
    std::vector<int64_t> ix;
    if (prim.contains("indices")) {
      auto f = accessor(prim.at("indices"));
      require(f.cols() == 1, "GLB indices must be scalar");
      for (int i = 0; i < f.rows(); ++i) {
        require(f(i, 0) >= 0 && f(i, 0) < v.rows() &&
                    std::floor(f(i, 0)) == f(i, 0),
                "GLB triangle index range");
        ix.push_back(int64_t(f(i, 0)));
      }
    } else
      for (int i = 0; i < v.rows(); ++i)
        ix.push_back(i);
    require(ix.size() % 3 == 0 && out.mesh.vertices.size() <= INT_MAX,
            "GLB triangle dimensions");
    for (size_t i = 0; i < ix.size(); i += 3)
      out.mesh.faces.push_back(
          Eigen::Vector3i(ix[i] + base, ix[i + 1] + base, ix[i + 2] + base));
    if (a.contains("JOINTS_0")) {
      auto js = accessor(a.at("JOINTS_0")), ws = accessor(a.at("WEIGHTS_0"));
      require(js.rows() == v.rows() && ws.rows() == v.rows() &&
                  js.cols() == 4 && ws.cols() == 4 && js.allFinite() &&
                  ws.allFinite(),
              "GLB skin attributes shape");
      for (int i = 0; i < v.rows(); ++i) {
        std::array<int64_t, 4> ids;
        for (int k = 0; k < 4; ++k) {
          require(js(i, k) >= 0 && js(i, k) < double(INT64_MAX) &&
                      std::floor(js(i, k)) == js(i, k),
                  "GLB skin joint index");
          ids[k] = int64_t(js(i, k));
        }
        joints.push_back(ids);
        weights.push_back(ws.row(i).transpose());
      }
    } else
      all = false;
  }
  if (all) {
    out.joints.resize(joints.size(), 4);
    out.weights.resize(joints.size(), 4);
    for (size_t i = 0; i < joints.size(); ++i)
      for (int k = 0; k < 4; ++k) {
        out.joints(i, k) = joints[i][k];
        out.weights(i, k) = weights[i][k];
      }
  }
  return out;
}
DatasetGlbSkin DatasetGlbScene::skin(size_t index) const {
  auto &s = impl_->json.at("skins").at(index);
  DatasetGlbSkin out;
  out.joints = s.at("joints").get<std::vector<int>>();
  for (int j : out.joints)
    require(j >= 0 && size_t(j) < nodes().size(), "GLB skin node index");
  out.inverse_bind.assign(out.joints.size(), Pose::Identity());
  if (s.contains("inverseBindMatrices")) {
    auto m = accessor(s.at("inverseBindMatrices"));
    require(m.rows() == int(out.joints.size()) && m.cols() == 16 &&
                m.allFinite(),
            "GLB inverse bind dimensions");
    for (size_t j = 0; j < out.joints.size(); ++j)
      for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
          out.inverse_bind[j](r, c) = m(j, c * 4 + r);
  }
  return out;
}
std::vector<Points>
dataset_skin_vertices(const DatasetGlbMesh &m, const DatasetGlbSkin &s,
                      const DatasetGlbTransforms &G,
                      std::optional<std::vector<size_t>> select) {
  require(m.joints.rows() == int(m.mesh.vertices.size()) &&
              m.weights.rows() == m.joints.rows() && m.weights.cols() == 4 &&
              s.inverse_bind.size() == s.joints.size(),
          "GLB skin inputs");
  std::vector<size_t> ix;
  if (select)
    ix = *select;
  else
    for (size_t i = 0; i < m.mesh.vertices.size(); ++i)
      ix.push_back(i);
  std::vector<Points> out(G.size(), Points(ix.size(), Vec3::Zero()));
  for (size_t t = 0; t < G.size(); ++t) {
    std::vector<Pose> J;
    for (size_t j = 0; j < s.joints.size(); ++j) {
      require(s.joints[j] >= 0 && size_t(s.joints[j]) < G[t].size(),
              "GLB skin transform node");
      J.push_back(multiply(G[t][s.joints[j]], s.inverse_bind[j]));
    }
    for (size_t i = 0; i < ix.size(); ++i) {
      size_t v = ix[i];
      require(v < m.mesh.vertices.size(), "GLB selected vertex index");
      double total = ((m.weights(v, 0) + m.weights(v, 1)) + m.weights(v, 2)) +
                     m.weights(v, 3);
      total = std::max(total, 1e-12);
      for (int k = 0; k < 4; ++k) {
        int64_t j = m.joints(v, k);
        require(j >= 0 && size_t(j) < J.size(), "GLB skin joint slot");
        double w = m.weights(v, k) / total;
        for (int r = 0; r < 3;
             ++r) { // Original NumPy einsum reduces even lanes, then odd lanes.
          double x = (J[j](r, 0) * m.mesh.vertices[v][0] +
                      J[j](r, 2) * m.mesh.vertices[v][2]) +
                     (J[j](r, 1) * m.mesh.vertices[v][1] + J[j](r, 3));
          out[t][i][r] += w * x;
        }
      }
    }
  }
  return out;
}
} // namespace htmr::emr::hoi
