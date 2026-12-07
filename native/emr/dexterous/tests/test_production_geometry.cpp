#include "production_geometry.hpp"
#include <cassert>
#include <iostream>
using namespace htmr::emr;
int main() {
  HandPoints p{
      {.1, .1, .1}, {.5, .5, .5}, {1.2, .2, .2}, {1.5, .5, .5}, {.5, .5, .5}};
  assert((hand_voxel_indices(p, 1.) == std::vector<int>{1, 3}));
  HandMesh m{{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}, {{0, 1, 2}}};
  auto s = hand_sample_surface(m, 20, 0);
  assert(s.points.size() == 20);
  for (size_t i = 0; i < s.points.size(); ++i) {
    assert(s.points[i].x() >= 0 && s.points[i].y() >= 0 &&
           s.points[i].x() + s.points[i].y() <= 1);
    assert(s.normals[i] == Eigen::Vector3d::UnitZ());
  }
  HandSamples flat;
  for (int x = 0; x < 5; ++x)
    for (int y = -1; y <= 1; ++y) {
      flat.points.push_back({x * .01, y * .001, .002});
      flat.normals.push_back({0, 0, 1});
    }
  auto line = hand_fit_centerline(flat, {1, 0, 0}, {0, 0, 1}, {0, 0, 0},
                                  {.04, 0, 0}, .003, 5);
  assert(line.size() == 5);
  for (int i = 0; i < 5; ++i)
    assert((line[i] - Eigen::Vector3d(i * .01, 0, .002)).norm() < 1e-15);
  auto K = hand_shape_operators(flat);
  assert(K.size() == 15);
  for (auto &k : K)
    assert(k.isZero(0));
  auto apex = hand_pad_apex(flat, std::vector<bool>(15, true), {1, 0, 0},
                            {0, 0, 1}, {});
  assert((apex.first - Eigen::Vector3d(.03, 0, .002)).norm() < 1e-15);
  assert(apex.second == Eigen::Vector3d::UnitZ());
  std::cout
      << "geometry voxel/area samples/centerline/apex/flat shape passed\n";
}
