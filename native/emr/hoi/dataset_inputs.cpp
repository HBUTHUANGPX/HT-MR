#include "dataset_inputs.hpp"
#include "object_motion.hpp"
#include <cmath>
#include <limits>
namespace htmr::emr::hoi {
std::array<std::vector<Pose>, 2> arctic_object_body_poses(const ManoMatrix &p) {
  if (p.cols() != 7 || !p.allFinite())
    throw std::invalid_argument(
        "ARCTIC object parameters must be finite T x 7");
  std::array<std::vector<Pose>, 2> out;
  for (int64_t t = 0; t < p.rows(); ++t) {
    Pose base = Pose::Identity(), hinge = Pose::Identity(), top;
    base.topLeftCorner<3, 3>() =
        rotation_vector_matrix(p.block<1, 3>(t, 1).transpose());
    base.topRightCorner<3, 1>() = p.block<1, 3>(t, 4).transpose() / 1000.;
    // Preserve the signed-zero multiplication in ARTICULATION_AXIS * angle.
    hinge.topLeftCorner<3, 3>() =
        rotation_vector_matrix(Vec3(0. * p(t, 0), 0. * p(t, 0), -1. * p(t, 0)));
    // NumPy small stacked matmul uses the ordered FMA inner product.
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) {
        double v = 0.;
        for (int k = 0; k < 4; ++k)
          v = std::fma(base(r, k), hinge(k, c), v);
        top(r, c) = v;
      }
    out[0].push_back(base);
    out[1].push_back(top);
  }
  return out;
}
std::array<RawMesh, 2>
arctic_object_mesh_parts(const RawMesh &mesh, std::span<const int64_t> labels) {
  if (labels.size() != mesh.vertices.size())
    throw std::invalid_argument("ARCTIC vertex label count");
  std::array<RawMesh, 2> out;
  for (int side = 0; side < 2; ++side) {
    std::vector<Eigen::Vector3i> faces;
    std::vector<int> remap(mesh.vertices.size(), -1);
    for (auto f : mesh.faces) {
      int top = 0;
      for (int j = 0; j < 3; ++j) {
        if (f[j] < 0 || size_t(f[j]) >= labels.size())
          throw std::invalid_argument("ARCTIC face index");
        top += labels[f[j]] == 0;
      }
      if ((top >= 2) == bool(side)) {
        faces.push_back(f);
        for (int j = 0; j < 3; ++j)
          remap[f[j]] = 0;
      }
    }
    // trimesh.submesh np.unique sorts used source vertex IDs; faces retain
    // order.
    for (size_t i = 0; i < remap.size(); ++i)
      if (remap[i] == 0) {
        remap[i] = int(out[side].vertices.size());
        out[side].vertices.push_back(mesh.vertices[i]);
      }
    for (auto f : faces) {
      for (int j = 0; j < 3; ++j)
        f[j] = remap[f[j]];
      out[side].faces.push_back(f);
    }
  }
  return out;
}
std::vector<int64_t> dataset_source_frames(int64_t n, double src, double dst,
                                           int64_t start, int64_t stop) {
  if (n < 0 || !std::isfinite(src) || !std::isfinite(dst) || src <= 0 ||
      dst <= 0)
    throw std::invalid_argument("dataset frame rate/count");
  double ratio = src / dst, rounded = std::round(ratio);
  if (!std::isfinite(ratio) || rounded < 1 || rounded >= double(INT64_MAX) ||
      std::abs(rounded - ratio) > 1e-6)
    throw std::invalid_argument("dataset target fps must divide source fps");
  start = std::max<int64_t>(0, start);
  stop = std::min(stop, n);
  if (start >= stop)
    throw std::invalid_argument("dataset empty frame window");
  int64_t stride = int64_t(rounded);
  std::vector<int64_t> frames;
  for (int64_t i = start; i < stop;) {
    frames.push_back(i);
    if (stride >= stop - i)
      break;
    i += stride;
  }
  return frames;
}
} // namespace htmr::emr::hoi
