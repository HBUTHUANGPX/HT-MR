#pragma once
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace htmr::emr::vis {
using Matrix =
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using Faces =
    Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
struct Color : Eigen::Vector4d {
  bool rgb_only = false;
  Color(double r, double g, double b)
      : Eigen::Vector4d(r, g, b, 1), rgb_only(true) {}
  Color(double r, double g, double b, double a) : Eigen::Vector4d(r, g, b, a) {}
  Color(const Eigen::Vector3d &c) : Color(c.x(), c.y(), c.z()) {}
  Color(const Eigen::Vector4d &c) : Eigen::Vector4d(c) {}
};
using RGB = std::array<uint8_t, 3>;
struct Image {
  int width = 0, height = 0;
  std::vector<uint8_t> pixels; // interleaved RGB, row major
};
struct Mesh {
  Matrix vertices;
  Faces faces;
};
struct Camera {
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  double fov_y = 40., near = 1e-3;
  Eigen::Vector3d forward() const;
  double focal(int height) const;
  Matrix project(const Matrix &points, int width, int height) const;
};
Camera look_at(const Eigen::Vector3d &eye, const Eigen::Vector3d &target,
               const Eigen::Vector3d &up = Eigen::Vector3d(0, 0, 1),
               double fov_y = 40., double near = 1e-3);
std::pair<Eigen::Vector3d, double> bounding_sphere(const Matrix &points);
Camera
frame_points(const Matrix &points,
             const Eigen::Vector3d &view_dir = Eigen::Vector3d(0, 1, -.5),
             const Eigen::Vector3d &up = Eigen::Vector3d(0, 0, 1),
             double fov_y = 40., double aspect = 4. / 3., double margin = 1.1);
// 3/4-channel colors accept normalized or 0..255 values. For explicit uint8
// colors (including all-zero/one values), divide RGB channels by 255 first.
class Scene {
public:
  explicit Scene(Color background = Color(1, 1, 1, 1), double ambient = .35,
                 double diffuse = .65,
                 std::optional<Eigen::Vector3d> light_dir = {});
  void clear();
  size_t num_meshes() const;
  size_t num_faces() const;
  Matrix vertices() const;
  void update_vertices(size_t index, const Matrix &vertices);
  Scene &add_mesh(const Matrix &vertices, const Faces &faces,
                  Color color = Color(.7, .7, .7, 1),
                  const std::optional<Matrix> &vertex_colors = {},
                  bool smooth = true);
  Scene &add_mesh(const Mesh &mesh, Color color = Color(.7, .7, .7, 1),
                  bool smooth = true);
  Scene &add_trimesh(const Mesh &mesh, Color color = Color(.7, .7, .7, 1),
                     bool smooth = true);
  Scene &add_spheres(const Matrix &centers, double radius,
                     Color color = Color(.9, .1, .1, 1), int subdivisions = 2);
  Scene &add_spheres(const Matrix &centers, const Eigen::VectorXd &radii,
                     const Matrix &colors, int subdivisions = 2);
  Scene &add_segments(const Matrix &starts, const Matrix &ends, double radius,
                      Color color = Color(.1, .3, .9, 1), int sections = 8,
                      bool head = false);
  Image render(const Camera &, int width = 640, int height = 480,
               int ssaa = 2) const;
  // Interleaved RGB float32, exactly width*height*3, before SSAA/quantization.
  std::vector<float> render_tensor(const Camera &, int width, int height) const;

private:
  struct StoredMesh {
    Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> vertices;
    Faces faces;
    Eigen::Matrix<float, Eigen::Dynamic, 4, Eigen::RowMajor> colors;
    bool smooth;
  };
  std::vector<StoredMesh> meshes_;
  Eigen::Vector3f background_;
  double ambient_, diffuse_;
  std::optional<Eigen::Vector3d> light_dir_;
};
// Pillow 13 default Aileron masks are exact at sizes 8..32, 48, 64.
// Other sizes 1..4096 use nearest-size bitmap scaling, not FreeType parity.
Image draw_text(const Image &, const std::string &text,
                std::array<int, 2> xy = {6, 6}, RGB color = {0, 0, 0},
                int font_size = 14);
Image compose_panels(const std::vector<Image> &images,
                     const std::optional<std::vector<std::string>> &titles = {},
                     std::optional<int> ncols = {}, int title_height = 24,
                     int gap = 4, RGB background = {255, 255, 255},
                     RGB text_color = {0, 0, 0}, int font_size = 16);
} // namespace htmr::emr::vis
