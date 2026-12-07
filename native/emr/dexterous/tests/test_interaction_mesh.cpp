#include "interaction_mesh.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
Eigen::MatrixXd read(std::istream &f) {
  int r, c;
  if (!(f >> r >> c))
    throw std::runtime_error("fixture header");
  Eigen::MatrixXd a(r, c);
  for (int i = 0; i < r; ++i)
    for (int j = 0; j < c; ++j)
      if (!(f >> a(i, j)))
        throw std::runtime_error("fixture values");
  return a;
}
HandPoints points(const Eigen::MatrixXd &a) {
  HandPoints p;
  for (int i = 0; i < a.rows(); ++i)
    p.push_back(a.row(i));
  return p;
}
void check(const Eigen::MatrixXd &a, const Eigen::MatrixXd &b, double tol,
           const char *name) {
  if (a.rows() != b.rows() || a.cols() != b.cols())
    throw std::runtime_error("shape");
  double error = (a - b).cwiseAbs().maxCoeff();
  std::cout << name << " max_abs=" << error << " tolerance=" << tol << '\n';
  if (!a.allFinite() || error > tol)
    throw std::runtime_error(name);
}
int main(int argc, char **argv) {
  try {
    if (argc != 2)
      throw std::runtime_error("expected original fixture path");
    std::ifstream f(argv[1]);
    auto p = read(f), L = read(f), kp = read(f), R = read(f), v = read(f),
         faces = read(f), tips = read(f), samples = read(f);
    check(interaction_laplacian(points(p), 30), L, 1e-14, "laplacian");
    check(interaction_palm_frame(kp), R, 1e-12, "palm frame");
    HandMesh mesh;
    mesh.vertices = points(v);
    for (int i = 0; i < faces.rows(); ++i)
      mesh.faces.push_back(faces.row(i).cast<int>());
    auto sampled =
        interaction_sample_object(mesh, points(tips), 400, 0, .01, 30);
    Eigen::MatrixXd actual(sampled.size(), 3);
    for (size_t i = 0; i < sampled.size(); ++i)
      actual.row(i) = sampled[i];
    check(actual, samples, 1e-14, "original seeded samples");
    // Frozen by pinned original laplacian_topology on the minimal 3D simplex.
    // Qz adds the infinity point internally; four input points are sufficient.
    HandPoints tetra{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    Eigen::Matrix4d expected;
    expected << 1, -.33333333333333331, -.33333333333333331,
        -.33333333333333331, -.43071523313500715, 1, -.28464238343249637,
        -.28464238343249637, -.43071523313500715, -.28464238343249637, 1,
        -.28464238343249637, -.43071523313500715, -.28464238343249637,
        -.28464238343249637, 1;
    check(interaction_laplacian(tetra, 1), expected, 1e-14,
          "four-point Delaunay");
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
