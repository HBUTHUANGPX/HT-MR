#pragma once
#include "emr/eval/robot_model.hpp"
#include "emr/human/body.hpp"
#include "render.hpp"

namespace htmr::emr::vis {
inline const Eigen::Vector3d FOOT_COLOR(.85, .45, .2);
inline const Eigen::Vector3d BODY_COLOR(.62, .66, .72);
inline const Eigen::Vector3d HUMAN_COLOR(.2, .45, .85);
struct FloorMesh {
  Matrix vertices;
  Faces faces;
  Matrix colors;
};
// Geom-local meshes, preserving reference Qhull triangle order and winding.
Mesh hull_mesh(const Matrix &points, const Eigen::VectorXd &radii);
FloorMesh floor_mesh(const Eigen::Vector3d &center, double half = 3.,
                     double tile = .5);
struct HumanSkeleton {
  std::vector<Matrix> points;
  std::vector<int> parents;
};
HumanSkeleton
human_skeleton(const HumanMotion &, double scale, double floor_dz = 0.,
               const std::optional<std::vector<std::string>> &joints = {});
struct RobotGeom {
  int geom;
  Matrix vertices;
  Faces faces;
};
class RobotRenderer {
public:
  // Borrows model: it must outlive the renderer and must not be moved while
  // borrowed. render_frame mutates its pose; concurrent access is unsupported.
  explicit RobotRenderer(eval::RobotModel &model, int width = 480,
                         int height = 360, std::string view = "visual");
  int width, height;
  std::string view;
  std::vector<RobotGeom> geoms;
  std::vector<Eigen::Vector3d> colors;
  std::vector<Matrix> geom_vertices() const;
  // q is xyz, wxyz, joints in model.joint_names order. Human points are already
  // scaled/floor-adjusted. Null human_points disables the human and camera
  // shift.
  Image
  render_frame(const Eigen::Ref<const Eigen::VectorXd> &q,
               const Matrix *human_points = nullptr,
               const std::vector<int> &parents = {},
               const std::string &label = "",
               const Eigen::Vector3d &human_offset = Eigen::Vector3d(1, 0, 0),
               const Eigen::Vector3d &view_dir = Eigen::Vector3d(0, 1, -.3),
               double distance = 4.2);

private:
  eval::RobotModel *model_;
};
} // namespace htmr::emr::vis
