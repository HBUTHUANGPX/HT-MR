#pragma once
#include "prepared_solver.hpp"
#include "clusters.hpp"
#include "emr/kinematics/robot.hpp"
#include <istream>
#include <string>
namespace htmr::emr {
struct DexterousHandSample {Eigen::Vector3d point,normal;Eigen::Matrix3d shape;bool valid=true,solver_valid=true;};
struct DexterousHandPad {int link;Eigen::Vector3d palmar,axis;std::vector<DexterousHandSample> samples;};
struct DexterousHandTip {int link;Eigen::Vector3d apex,belly;};
struct DexterousHandSurface {int link;Eigen::Vector3d point;};
struct DexterousHandPlane {Eigen::Vector3d normal;double offset;};
struct DexterousHandPalmTest {int link;double cover_radius;std::vector<Eigen::Vector3d> axis,points;};
struct DexterousHandGeometry {
  std::vector<std::string> link_names,joint_names;
  std::vector<DexterousHandPad> pads;
  std::vector<DexterousHandTip> tips;
  std::vector<DexterousRowCapsule> capsules;
  std::vector<Eigen::Vector2i> self_pairs;int finger_pairs=0;
  std::vector<DexterousHandSurface> surface;
  int palm_link=0,palm_candidates=8;
  std::vector<DexterousHandPlane> palm_planes,palm_coarse_planes;
  std::vector<DexterousHandPalmTest> palm_tests;
};
struct DexterousHandFrame {
  // Human/frame-derived targets only. Static geometry, poses, Jacobians, selected
  // samples and collision rows are overwritten by the native model below.
  DexterousRowInput targets;
  std::vector<Eigen::Vector3d> psi;
  std::vector<int> style_pads;
  std::vector<DexterousHandPlane> object_planes; // equal plane count per part
  Eigen::VectorXd object_parts;
  Eigen::Vector3d object_center=Eigen::Vector3d::Zero();double object_radius=0;
  int near_count=32,active_pads=8,cull_k=48,cull_min=0;
  double near_mm=1;
};
// Runtime hand path: original geometry tables + URDF -> native FK/Jacobian ->
// discrete pad/object/palm selection -> rows -> native QP/converge. It needs no
// caller-supplied FK or selection callback. Raw-mesh table derivation and human
// frame preparation are separate, explicit boundaries.
class DexterousHandModel {
public:
  DexterousHandModel(DexterousHandGeometry,const std::string& urdf,int cluster_size=32);
  static DexterousHandModel load(std::istream&,const std::string& urdf,int cluster_size=32);
  DexterousPreparedState prepare(const Eigen::VectorXd&,const DexterousHandFrame&) const;
  DexterousConvergeResult solve(const Eigen::VectorXd&,const DexterousHandFrame&,
      const DexterousPreparedBounds&,const DexterousPreparedOptions&,int max_iterations) const;
  const RobotKinematics& robot()const{return robot_;}
  const DexterousHandGeometry& geometry()const{return geometry_;}
private:
  DexterousHandGeometry geometry_;RobotKinematics robot_;
  std::vector<std::string> body_links_;
  Clusters clusters_;
  std::vector<int> sphere_links_;std::vector<Eigen::Vector3d> sphere_centres_;std::vector<double> sphere_radii_;
};
DexterousHandFrame load_dexterous_hand_frame(std::istream&,const DexterousHandGeometry&);
}
