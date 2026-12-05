#include "human_preparation.hpp"
#include <cassert>
#include <iostream>
using namespace htmr::emr;
int main() {
  auto map = smplx_hand_keypoint_map("right", {0, 3, 6, 9, 12});
  assert(map.joints[0] == "right_wrist" && map.joints[1] == "right_thumb1" &&
         map.keypoint_vertices[20] == 12);
  HumanMotion m;
  m.human_model = "test";
  m.joint_names = {"wrist"};
  m.parents = {-1};
  m.rest_positions = {{0, 0, 0}};
  m.positions = {{0, 0, 0}};
  m.rotations = {Eigen::Matrix3d::Identity()};
  HumanHandSurface surf;
  surf.vertices.resize(1);
  surf.regions.resize(21);
  HumanHandKeypointMap mapping;
  mapping.joints[0] = "wrist";
  surf.vertices[0].push_back({0, 0, 0});
  for (int f = 0; f < 5; ++f)
    for (int k = 0; k < 4; ++k) {
      int j = 1 + 4 * f + k;
      surf.vertices[0].push_back({.03 + .02 * k, .04 - .02 * f, 0});
      mapping.keypoint_vertices[j] = j;
      surf.regions[j] = 3 * f + std::min(k, 2);
    }
  surf.normals = {HandPoints(21, Eigen::Vector3d(0, 0, -1))};
  surf.palmar = std::vector<bool>(21, true);
  auto hand = prepare_human_hand(m, surf, mapping, "right");
  assert(hand.frames.size() == 1);
  assert((hand.frames[0].palm.col(2) - Eigen::Vector3d(0, 0, -1)).norm() <
         1e-14);
  for (auto &n : hand.frames[0].pad_normal)
    assert(n == Eigen::Vector3d(0, 0, -1));
  auto left = prepare_human_hand(m, surf, mapping, "left");
  assert(left.frames[0].palmar[15] == Eigen::Vector3d(0, 0, 1));
  assert(hand.frames[0].palmar[15] == Eigen::Vector3d(0, 0, -1));
  surf.apex_vertices = std::array<int,5>{3,7,11,15,19};
  auto bound = prepare_human_hand(m, surf, mapping, "right");
  for(int f=0;f<5;++f)
    assert(bound.frames[0].apex[f] == surf.vertices[0][(*surf.apex_vertices)[f]]);
  bool rejected = false;
  mapping.keypoint_vertices[4] = -1;
  try {
    prepare_human_hand(m, surf, mapping, "right");
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  assert(rejected);
  std::cout
      << "HumanMotion surface preparation and missing-tip rejection passed\n";
}
