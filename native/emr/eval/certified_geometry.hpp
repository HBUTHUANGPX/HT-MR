#pragma once
#include "emr/dexterous/geometry_accelerators.hpp"
#include "umr/array.hpp"
#include "umr/value.hpp"
#include <functional>
#include <memory>
#include <optional>

namespace htmr::emr {
// argv[0] is check-certified-geometry (not the executable/group prefix).
int certified_geometry_main(int argc, char **argv);
} // namespace htmr::emr

namespace htmr::emr::certified {
class ScopedMode {
public:
  explicit ScopedMode(bool certified);
  ~ScopedMode();
  ScopedMode(const ScopedMode &) = delete;
  ScopedMode &operator=(const ScopedMode &) = delete;

private:
  const Accelerators *previous_;
};
inline constexpr int CERTIFIED_VERSION = 2;
inline constexpr double SAMPLE_EDGE = 5e-4, DIST_TOL = 1e-7, WIND_TOL = 1e-8;
inline constexpr std::size_t DISK_MIN_FACES = 10000;
bool certified_enabled();
std::optional<std::filesystem::path> geometry_cache_dir();
// Parameters are a canonical string. Native cache keys are deliberately
// namespaced: their conservative grids need not equal Python's sampled grids.
std::string geometry_key(const HandMesh &, const std::string &parameters = "");
std::optional<umr::Cache>
load_cached(const std::string &kind, const std::string &key, std::size_t faces);
void save_cached(const std::string &kind, const std::string &key,
                 std::size_t faces, const umr::Cache &);

struct DistanceBounds {
  std::vector<double> lower, upper;
};
class SurfaceBounds {
public:
  HandPoints samples;
  double cover = 0, slack = 0;
  static SurfaceBounds build(const HandMesh &, double edge = SAMPLE_EDGE);
  DistanceBounds bounds(const HandPoints &,
                        std::optional<double> reach = {}) const;
  umr::Cache to_npz_dict() const;
  static SurfaceBounds from_npz_dict(const umr::Cache &);

private:
  struct Index;
  std::shared_ptr<const Index> index_;
  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  void index();
};
std::shared_ptr<const SurfaceBounds> surface_bounds(const HandMesh &,
                                                    double edge = SAMPLE_EDGE);

struct WindingCap {
  Eigen::Vector3d lower = Eigen::Vector3d::Zero(),
                  upper = Eigen::Vector3d::Zero();
  HandMesh cap;
  std::size_t num_boundary_edges = 0;
  explicit WindingCap(const HandMesh &);
  std::vector<bool> outside_box(const HandPoints &) const;
  // Caller supplies points outside the original bounding box.
  std::vector<std::int8_t> decide(const HandPoints &) const;
};
std::shared_ptr<const WindingCap> winding_cap(const HandMesh &);
std::vector<double> winding_number(const HandPoints &, const HandMesh &);

class ChainRegions {
public:
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  double pitch = .001;
  Eigen::Vector3i shape = Eigen::Vector3i::Zero();
  std::vector<std::int32_t> labels;
  std::vector<std::int64_t> n;
  HandMesh chain;
  // Conservative triangle/cube intersection instead of materializing billions
  // of subdivision samples. The integer-region and checked-crossing proof is
  // the same; undecidable points always fall back to the original exact sum.
  static ChainRegions build(const HandMesh &, const WindingCap &);
  std::vector<std::int8_t> decide(const HandPoints &, const WindingCap &) const;
  umr::Cache to_npz_dict() const;
  static ChainRegions from_npz_dict(const umr::Cache &);

private:
  struct Index;
  std::shared_ptr<const Index> index_;
  void index();
};
std::shared_ptr<const ChainRegions> chain_regions(const HandMesh &);
std::vector<bool> exact_winding_inside(const HandPoints &, const HandMesh &);

struct UpperGrid {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  double pitch = .002;
  Eigen::Vector3i shape = Eigen::Vector3i::Zero();
  std::vector<float> values;
  using UpperFunction = std::function<std::vector<double>(const HandPoints &)>;
  static UpperGrid build(const UpperFunction &, const Eigen::Vector3d &lower,
                         const Eigen::Vector3d &upper, double pitch = .002);
  std::vector<double> operator()(const HandPoints &) const;
  umr::Cache to_npz_dict() const;
  static UpperGrid from_npz_dict(const umr::Cache &);
};
std::shared_ptr<const UpperGrid> upper_grid(const HandMesh &,
                                            const UpperGrid::UpperFunction &,
                                            const std::string &key_extra = "");

// NumPy array_equal semantics (shape, numeric cross-dtype values, optional
// paired NaNs, signed zero equality); no tolerance or byte-only shortcut.
bool arrays_equal(const umr::Array &, const umr::Array &,
                  bool equal_nan = false);
struct Comparison {
  std::size_t clips = 0, frames = 0, cache_clips = 0, run_clips = 0;
  umr::Value bad_ab = umr::Value::array(), bad_cache = umr::Value::array(),
             bad_run = umr::Value::array(), maxdiff = umr::Value::object();
  std::string report;
};
Comparison
compare_directories(const std::filesystem::path &a,
                    const std::filesystem::path &b,
                    const std::filesystem::path &cache,
                    const std::optional<std::filesystem::path> &run = {});
} // namespace htmr::emr::certified
