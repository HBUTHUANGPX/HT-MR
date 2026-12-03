#pragma once
#include <array>
#include <algorithm>
#include <stdexcept>
#include <map>
#include <mujoco/mujoco.h>
#include <vector>
namespace umr {
using Vec3 = std::array<double, 3>;
struct SlotTemplate {
  std::vector<int> geom_ids;
  std::vector<std::array<float, 3>> positions, normals, root_points;
};
std::vector<Vec3> template_world(const mjData *, const SlotTemplate &,
                                 const std::vector<int> &,
                                 bool normals = false);
std::vector<double> template_world_z(const mjData *, const SlotTemplate &,
                                     const std::vector<int> &);
std::vector<Vec3> legacy_template_world(const mjData *, const SlotTemplate &,
                                        const std::vector<int> &,
                                        bool normals = false);
class SlotKinematics {
  const mjModel *model_;
  const mjData *data_;
  const SlotTemplate &template_;
  bool legacy_ = false;
  // Slot IDs index the immutable template. Invalidation drops validity only,
  // so Jacobian vector allocations survive a pose change.
  template<class T> class SlotCache {
    std::vector<T> values_;
    std::vector<unsigned char> valid_;
    size_t count_ = 0;
  public:
    explicit SlotCache(size_t size) : values_(size), valid_(size, 0) {}
    bool contains(int id) const {
      return id >= 0 && static_cast<size_t>(id) < valid_.size() && valid_[id];
    }
    bool empty() const { return count_ == 0; }
    T &operator[](int id) {
      auto &flag = valid_.at(id);
      if (!flag) { flag = 1; ++count_; }
      return values_[id];
    }
    const T &at(int id) const {
      if (!contains(id)) throw std::out_of_range("invalid slot cache entry");
      return values_[id];
    }
    void clear() {
      std::fill(valid_.begin(), valid_.end(), 0);
      count_ = 0;
    }
  };
  SlotCache<Vec3> points_, normals_;
  SlotCache<double> z_;
  SlotCache<std::pair<std::vector<double>, std::vector<double>>> jac_;
  SlotCache<std::vector<double>> normal_jac_;

public:
  SlotKinematics(const mjModel *m, const mjData *d, const SlotTemplate &t,
                 bool legacy = false)
      : model_(m), data_(d), template_(t), legacy_(legacy),
        points_(t.geom_ids.size()), normals_(t.geom_ids.size()),
        z_(t.geom_ids.size()), jac_(t.geom_ids.size()),
        normal_jac_(t.geom_ids.size()) {}
  // Model/template contents must remain immutable for this cache's lifetime.
  bool matches(const mjModel *m, const mjData *d, const SlotTemplate &t,
               bool legacy) const {
    return model_ == m && data_ == d && &template_ == &t && legacy_ == legacy;
  }
  // Required after changing the mjData pose; retains storage, never values.
  void reset();
  void ensure(const std::vector<int> &);
  std::vector<Vec3> points(const std::vector<int> &);
  std::vector<Vec3> normals(const std::vector<int> &);
  std::vector<double> points_z(const std::vector<int> &);
  const Vec3 &point(int);
  const Vec3 &normal(int);
  const std::pair<std::vector<double>, std::vector<double>> &jacobians(int);
  const std::vector<double> &normal_jacobian(int);
  void prefetch_normal_jacobians(const std::vector<int> &ids);
};
} // namespace umr
