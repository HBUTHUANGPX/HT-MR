#include "dataset_inputs_humoto.hpp"
#include "emr/dexterous/geometry_backend.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
namespace htmr::emr::hoi {
namespace {
Vec3 column_scale(const Pose &p) {
  Vec3 s;
  for (int j = 0; j < 3; ++j)
    s[j] = detail::scipy_norm3(p(0, j), p(1, j), p(2, j));
  return s;
}
Pose orthonormal(Pose p) {
  auto s = column_scale(p);
  for (int j = 0; j < 3; ++j) {
    if (!(s[j] > 0) || !std::isfinite(s[j]))
      throw std::invalid_argument("HUMOTO nonfinite/zero scale");
    for (int i = 0; i < 3; ++i)
      p(i, j) /= s[j];
  }
  return p;
}
} // namespace
DatasetMixamoClip read_humoto_raw(const std::filesystem::path &root,
                                  const std::string &name, double fps) {
  if (!std::isfinite(fps) || fps <= 0)
    throw std::invalid_argument("HUMOTO invalid fps");
  DatasetMixamoClip out;
  out.name = name;
  out.fps = fps;
  out.scene = std::make_shared<DatasetGlbScene>(root / "humoto" / name /
                                                (name + ".glb"));
  auto keys = out.scene->key_times();
  if (keys.empty())
    throw std::invalid_argument("HUMOTO animation has no keys");
  double step = 1. / fps,
         count = std::ceil(((keys.back() + 1e-9) - keys.front()) / step);
  if (!std::isfinite(count) || count < 1 || count >= double(PTRDIFF_MAX))
    throw std::invalid_argument("HUMOTO frame count overflow");
  // NumPy arange fills using the representable difference of its first two
  // values.
  double delta = (keys.front() + step) - keys.front();
  out.times.resize(size_t(count));
  for (size_t i = 0; i < out.times.size(); ++i)
    out.times[i] = keys.front() + double(i) * delta;
  out.globals_all = out.scene->global_transforms(out.times);
  auto skin = out.scene->skin();
  out.joint_global.resize(out.times.size());
  for (size_t j = 0; j < skin.joints.size(); ++j) {
    auto name_ = out.scene->nodes()[skin.joints[j]].name;
    if (name_.starts_with("mixamorig:"))
      name_.erase(0, 10);
    out.joint_names.push_back(name_);
    out.joint_bind.push_back(
        orthonormal(geometry_backend::inverse4(skin.inverse_bind[j])));
  }
  for (size_t t = 0; t < out.times.size(); ++t)
    for (int node : skin.joints)
      out.joint_global[t].push_back(orthonormal(out.globals_all[t][node]));
  std::vector<int> object_nodes;
  for (size_t i = 0; i < out.scene->nodes().size(); ++i) {
    const auto &node = out.scene->nodes()[i];
    if (node.mesh < 0 || node.skin >= 0)
      continue;
    NativeHoiRawBody body;
    body.name = node.name;
    body.mesh = out.scene->mesh(node.mesh).mesh;
    Vec3 first = column_scale(out.globals_all[0][i]), lo = first, hi = first;
    for (size_t t = 0; t < out.times.size(); ++t) {
      auto scale = column_scale(out.globals_all[t][i]);
      lo = lo.cwiseMin(scale);
      hi = hi.cwiseMax(scale);
      body.poses.push_back(orthonormal(out.globals_all[t][i]));
    }
    if ((hi - lo).maxCoeff() > 1e-6)
      throw std::invalid_argument("HUMOTO object changes scale over time: " +
                                  body.name);
    for (auto &v : body.mesh.vertices)
      for (int j = 0; j < 3; ++j)
        v[j] *= first[j];
    body.metadata.set("source_node", umr::Value::integer(std::to_string(i)));
    body.metadata.set("coordinate_system", umr::Value::string("Y-up"));
    out.objects.push_back(std::move(body));
    object_nodes.push_back(int(i));
  }
  // Preserve nearest object ancestor as well as the complete world-space pose
  // stream.
  for (size_t i = 0; i < object_nodes.size(); ++i) {
    int p = out.scene->nodes()[object_nodes[i]].parent;
    while (p >= 0) {
      auto it = std::find(object_nodes.begin(), object_nodes.end(), p);
      if (it != object_nodes.end()) {
        out.objects[i].parent = size_t(it - object_nodes.begin());
        break;
      }
      p = out.scene->nodes()[p].parent;
    }
  }
  return out;
}
} // namespace htmr::emr::hoi
