#include "umr/kinematics.hpp"
#include "umr/numerics.hpp"
#include "umr/normal_backend.hpp"
#include "umr/profile.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
extern "C" void geometry(int, const int *, const int *, const double *,
                         const double *, const double *, int, double *);
extern "C" void batch_jac(uintptr_t, uintptr_t, int, const int *,
                          const double *, const double *, double *, double *,
                          double *);
namespace umr {
namespace {
std::map<int, std::vector<size_t>> groups(const SlotTemplate &t,
                                          const std::vector<int> &ids) {
  DeepProfileStage profile("kin_group_slots");
  std::map<int, std::vector<size_t>> g;
  for (size_t i = 0; i < ids.size(); ++i)
    g[t.geom_ids.at(ids[i])].push_back(i);
  return g;
}
} // namespace
std::vector<Vec3> template_world(const mjData *d, const SlotTemplate &t,
                                 const std::vector<int> &ids, bool normal) {
  DeepProfileStage profile("kin_template_world");
  auto out = deep_profile_call("kin_world_output_size_init", [&] {
    return std::vector<Vec3>(ids.size());
  });
  for (const auto &[geom, indices] : groups(t, ids)) {
    std::vector<double> local;
    DeepProfileStage packing("kin_world_local_pack_and_transform");
    deep_profile_call("kin_world_local_reserve_pack", [&] {
      local.reserve(indices.size() * 3);
      for (auto i : indices)
        for (float x : (normal ? t.normals : t.positions).at(ids[i]))
          local.push_back(x);
    });
    auto product = deep_profile_call("kin_world_matmul_with_output", [&] {
      return matmul({local.data(), indices.size(), 3, 3, 1},
                    {d->geom_xmat + geom * 9, 3, 3, 1, 3});
    });
    DeepProfileStage scatter("kin_world_scatter");
    for (size_t j = 0; j < indices.size(); ++j)
      for (size_t k = 0; k < 3; ++k)
        out[indices[j]][k] =
            normal ? product[j * 3 + k]
                   : product[j * 3 + k] + d->geom_xpos[geom * 3 + k];
  }
  if (normal) {
    DeepProfileStage normalize("kin_world_normalize");
    for (auto &v : out) {
      double n = row_norm3(v.data());
      double divisor = std::isnan(n) ? n : std::max(n, 1e-12);
      for (auto &x : v)
        x /= divisor;
    }
  }
  return out;
}
std::vector<double> template_world_z(const mjData *d, const SlotTemplate &t,
                                     const std::vector<int> &ids) {
  DeepProfileStage profile("kin_template_world_z");
  auto out = deep_profile_call("kin_world_output_size_init", [&] {
    return std::vector<double>(ids.size());
  });
  for (const auto &[geom, indices] : groups(t, ids)) {
    std::vector<double> local;
    DeepProfileStage packing("kin_world_local_pack_and_transform");
    deep_profile_call("kin_world_local_reserve_pack", [&] {
      local.reserve(indices.size() * 3);
      for (auto i : indices)
        for (float x : t.positions.at(ids[i]))
          local.push_back(x);
    });
    auto product = deep_profile_call("kin_world_matmul_with_output", [&] {
      return matmul({local.data(), indices.size(), 3, 3, 1},
                    {d->geom_xmat + geom * 9 + 6, 3, 1, 1, 1});
    });
    DeepProfileStage scatter("kin_world_scatter");
    for (size_t j = 0; j < indices.size(); ++j)
      out[indices[j]] = product[j] + d->geom_xpos[geom * 3 + 2];
  }
  return out;
}
std::vector<Vec3> legacy_template_world(const mjData *d, const SlotTemplate &t,
                                        const std::vector<int> &ids,
                                        bool normal) {
  std::vector<double> local;
  for (const auto &v : normal ? t.normals : t.positions)
    local.insert(local.end(), v.begin(), v.end());
  // The historical ABI expects contiguous binary64 locals, including all slots.
  std::vector<Vec3> out(ids.size());
  for (int id : ids)
    (void)t.geom_ids.at(id);
  geometry(static_cast<int>(ids.size()), ids.data(), t.geom_ids.data(),
           local.data(), d->geom_xmat, d->geom_xpos, !normal,
           reinterpret_cast<double *>(out.data()));
  return out;
}
void SlotKinematics::reset() {
  points_.clear(); normals_.clear(); z_.clear();
  jac_.clear(); normal_jac_.clear();
}
std::vector<Vec3> SlotKinematics::points(const std::vector<int> &ids) {
  DeepProfileStage profile("kin_points");
  if (legacy_ && points_.empty()) {
    std::vector<int> all(template_.geom_ids.size());
    std::iota(all.begin(), all.end(), 0);
    auto dense = legacy_template_world(data_, template_, all);
    for (size_t i = 0; i < all.size(); ++i) {
      points_[all[i]] = dense[i];
      z_[all[i]] = dense[i][2];
    }
  }
  std::vector<int> missing;
  deep_profile_call("kin_cache_missing_collect", [&] {
    for (int id : ids)
      if (!points_.contains(id))
        missing.push_back(id);
  });
  auto values = template_world(data_, template_, missing);
  deep_profile_call("kin_cache_values_insert", [&] {
    for (size_t i = 0; i < missing.size(); ++i) {
      points_[missing[i]] = values[i];
      z_[missing[i]] = values[i][2];
    }
  });
  std::vector<Vec3> out;
  deep_profile_call("kin_cache_output_copy", [&] {
    for (int id : ids)
      out.push_back(points_.at(id));
  });
  return out;
}
std::vector<Vec3> SlotKinematics::normals(const std::vector<int> &ids) {
  DeepProfileStage profile("kin_normals");
  if (legacy_ && normals_.empty()) {
    std::vector<int> all(template_.geom_ids.size());
    std::iota(all.begin(), all.end(), 0);
    auto dense = legacy_template_world(data_, template_, all, true);
    for (size_t i = 0; i < all.size(); ++i) {
      double divisor = std::max(row_norm3(dense[i].data()), 1e-12);
      for (auto &v : dense[i])
        v /= divisor;
      normals_[all[i]] = dense[i];
    }
  }
  std::vector<int> missing;
  deep_profile_call("kin_cache_missing_collect", [&] {
    for (int id : ids)
      if (!normals_.contains(id))
        missing.push_back(id);
  });
  auto values = template_world(data_, template_, missing, true);
  deep_profile_call("kin_cache_values_insert", [&] {
    for (size_t i = 0; i < missing.size(); ++i)
      normals_[missing[i]] = values[i];
  });
  std::vector<Vec3> out;
  deep_profile_call("kin_cache_output_copy", [&] {
    for (int id : ids)
      out.push_back(normals_.at(id));
  });
  return out;
}
std::vector<double> SlotKinematics::points_z(const std::vector<int> &ids) {
  DeepProfileStage profile("kin_points_z");
  if (legacy_) {
    auto p = points(ids);
    std::vector<double> z;
    for (const auto &v : p)
      z.push_back(v[2]);
    return z;
  }
  std::vector<int> missing;
  deep_profile_call("kin_cache_missing_collect", [&] {
    for (int id : ids)
      if (!z_.contains(id) && !points_.contains(id))
        missing.push_back(id);
  });
  auto values = template_world_z(data_, template_, missing);
  deep_profile_call("kin_cache_values_insert", [&] {
    for (size_t i = 0; i < missing.size(); ++i)
      z_[missing[i]] = values[i];
  });
  std::vector<double> out;
  deep_profile_call("kin_cache_output_copy", [&] {
    for (int id : ids)
      out.push_back(points_.contains(id) ? points_.at(id)[2] : z_.at(id));
  });
  return out;
}
void SlotKinematics::ensure(const std::vector<int> &ids) {
  DeepProfileStage profile("kin_ensure");
  auto ordered = deep_profile_call("kin_ensure_copy_sort_unique", [&] {
    auto ordered = ids;
    std::sort(ordered.begin(), ordered.end());
    ordered.erase(std::unique(ordered.begin(), ordered.end()), ordered.end());
    return ordered;
  });
  for (int id : ordered) {
    if (!legacy_) {
      jacobians(id);
      continue;
    }
    if (jac_.contains(id))
      continue;
    const auto &p = point(id);
    const auto &n = normal(id);
    auto &j = jac_[id];
    j.first.assign(3 * model_->nv, 0.);
    j.second.assign(3 * model_->nv, 0.);
    auto &jn = normal_jac_[id];
    jn.assign(3 * model_->nv, 0.);
    int body = model_->geom_bodyid[template_.geom_ids.at(id)];
    batch_jac(reinterpret_cast<uintptr_t>(model_),
              reinterpret_cast<uintptr_t>(data_), 1, &body, p.data(), n.data(),
              j.first.data(), j.second.data(), jn.data());
  }
}
const Vec3 &SlotKinematics::point(int id) {
  if (!points_.contains(id))
    points({id});
  return points_.at(id);
}
const Vec3 &SlotKinematics::normal(int id) {
  if (!normals_.contains(id))
    normals({id});
  return normals_.at(id);
}
const std::pair<std::vector<double>, std::vector<double>> &
SlotKinematics::jacobians(int id) {
  DeepProfileStage profile("kin_jacobians");
  deep_profile_count("kin_jacobian_requests", 1);
  if (!jac_.contains(id)) {
    deep_profile_count("kin_jacobian_cache_misses", 1);
    const auto &p = point(id);
    auto &j = deep_profile_call(
        "kin_jacobian_cache_insert_size_init", [&]() -> auto & {
          auto &j = jac_[id];
          j.first.assign(3 * model_->nv, 0.);
          j.second.assign(3 * model_->nv, 0.);
          return j;
        });
    // Logical payload initialized for two vectors, not allocator calls/bytes.
    // Capacity may already exist from an earlier pose.
    deep_profile_count("kin_jacobian_buffer_size_requests", 2);
    deep_profile_count("kin_jacobian_buffer_payload_bytes",
                       6 * model_->nv * sizeof(double));
    int body = model_->geom_bodyid[template_.geom_ids.at(id)];
    deep_profile_call("kin_mj_jac", [&] {
      mj_jac(model_, data_, j.first.data(), j.second.data(), p.data(), body);
    });
  }
  return jac_.at(id);
}
const std::vector<double> &SlotKinematics::normal_jacobian(int id) {
  DeepProfileStage profile("kin_normal_jacobian");
  deep_profile_count("kin_normal_jacobian_requests", 1);
  if (!normal_jac_.contains(id)) {
    deep_profile_count("kin_normal_jacobian_cache_misses", 1);
    auto n = normal(id);
    const auto &j = jacobians(id).second;
    double skew[9] = {0., -n[2], n[1], n[2], 0., -n[0], -n[1], n[0], 0.};
    for (auto &x : skew)
      x = -x;
    // Includes result sizing/zero initialization and BLAS dispatch; retained
    // capacity avoids allocation. This is not pure arithmetic or malloc time.
    deep_profile_call("kin_normal_jacobian_matmul_store", [&] {
      deep_profile_call("kin_normal_jacobian_matmul_with_output", [&] {
        matmul_into({skew, 3, 3, 3, 1},
                    {j.data(), 3, static_cast<size_t>(model_->nv), model_->nv, 1},
                    normal_jac_[id]);
      });
    });
    deep_profile_count("kin_normal_jacobian_output_size_requests", 1);
    deep_profile_count("kin_normal_jacobian_output_payload_bytes",
                       3 * model_->nv * sizeof(double));
  }
  return normal_jac_.at(id);
}
void SlotKinematics::prefetch_normal_jacobians(const std::vector<int> &ids) {
  auto *backend = normal_jacobian_backend();
  if (!backend || ids.empty()) return;
  if (legacy_) throw std::invalid_argument("GPU normal backend does not support legacy geometry");
  std::vector<int> missing;
  std::vector<double> normals, rotations;
  for (int id : ids) {
    if (normal_jac_.contains(id) || std::find(missing.begin(), missing.end(), id) != missing.end()) continue;
    const auto &n = normal(id);
    const auto &j = jacobians(id).second;
    missing.push_back(id);
    normals.insert(normals.end(), n.begin(), n.end());
    rotations.insert(rotations.end(), j.begin(), j.end());
  }
  if (missing.empty()) return;
  auto values = backend->compute(normals, rotations, model_->nv);
  const size_t stride = 3 * model_->nv;
  if (values.size() != missing.size() * stride)
    throw std::runtime_error("normal backend returned incorrect output size");
  for (size_t i = 0; i < missing.size(); ++i)
    normal_jac_[missing[i]].assign(values.begin() + i * stride, values.begin() + (i + 1) * stride);
}
} // namespace umr
