#include "object_trajectory.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr::hoi;
void check(bool b,const char*m){if(!b)throw std::runtime_error(m);}
void near(double a,double b,double tol=2e-12){check(std::isfinite(a)&&std::abs(a-b)<=tol,"value mismatch");}
Pose pose(const Vec3&p){Pose t=Pose::Identity();t.block<3,1>(0,3)=p;return t;}
template<class F>void invalid(F f){bool caught=false;try{f();}catch(const std::invalid_argument&){caught=true;}check(caught,"invalid input accepted");}
int main(){try{
  // Interior points must be omitted, vertices kept in mesh order, not Qhull order.
  Points cube{{0,0,0},{1,1,1},{-1,-1,-1},{1,-1,1},{-1,1,-1},{1,1,-1},{-1,-1,1},{1,-1,-1},{-1,1,1}};
  auto hull=hull_support(cube);check(!hull.degenerate&&hull.indices==std::vector<std::size_t>({1,2,3,4,5,6,7,8}),"native cube hull order");
  Points flat{{0,0,0},{1,0,0},{1,1,0},{0,1,0},{.5,.5,0}};
  auto deg=hull_support(flat);check(deg.degenerate&&deg.vertices.size()==5&&deg.indices.back()==4,"degenerate mesh must retain every vertex");
  check(hull_support({}).degenerate,"empty hull fallback");
  // KDTree includes the interior point; samples 1/2/3 are intentionally ignored.
  MeshClip clip{{Pose::Identity()},{MeshPart{cube,{Pose::Identity()}}},{},30};ObjectGeometry geometry(clip);
  std::vector<Points> hand(1,Points(9,Vec3(8,8,8)));hand[0][1]=Vec3::Zero();hand[0][4]={.1,0,0};
  near(geometry.hand_distance(hand)(0),.1);
  check(std::isinf(geometry.hand_distance(hand,{},.1)(0)),"strict KDTree distance_upper_bound");
  check(std::isinf(geometry.hand_distance(hand,std::array<unsigned char,1>{0})(0)),"masked frame measured");
  hand[0][0]=Vec3::Zero();near(geometry.hand_distance(hand)(0),0);
  check(std::isinf(geometry.hand_distance(hand,{},0)(0)),"zero upper bound must exclude even exact hits");
  invalid([&]{geometry.hand_distance({});});
  invalid([&]{geometry.hand_distance(hand,{},-1);});
  invalid([&]{geometry.hand_distance(hand,{},std::numeric_limits<double>::quiet_NaN());});
  // Moving the owner must not invalidate native tree storage/pointers.
  ObjectGeometry relocated(std::move(geometry));near(relocated.hand_distance(hand)(0),0);
  // Gaussian quaternion sign alignment across the pi cut must not jump to zero.
  std::vector<Pose> p(3,Pose::Identity());for(int t=0;t<3;++t){p[t](0,3)=t;p[t].block<3,3>(0,0)=Eigen::AngleAxisd((179.+t)*std::acos(-1.)/180.,Vec3::UnitZ()).toRotationMatrix();}
  auto smoothed=smooth_object_poses(p,1);near(smoothed[1](0,3),1);near(smoothed[1](0,0),-1,1e-12);
  check((smooth_object_poses(p,0)[0].array()==p[0].array()).all(),"disabled smoothing changed pose");
  auto held=smooth_off_contact(p,std::array<unsigned char,3>{1,1,1},1,2,2);
  for(int t=0;t<3;++t)near((held[t]-p[t]).norm(),0,2e-12);
  check(smooth_object_poses({},1).empty(),"empty smooth sequence");
  invalid([&]{smooth_object_poses(p,std::numeric_limits<double>::quiet_NaN());});
  auto position_only=smooth_off_contact(p,std::array<unsigned char,3>{0,0,0},0,1,0);
  auto rotation_only=smooth_off_contact(p,std::array<unsigned char,3>{0,0,0},0,0,1);
  for(int t=0;t<3;++t){near((position_only[t].block<3,3>(0,0)-p[t].block<3,3>(0,0)).norm(),0,0);near(rotation_only[t](0,3),p[t](0,3),0);}
  std::array<Mat3,1> r0{Mat3::Identity()},r1{Eigen::AngleAxisd(std::acos(-1.)/2,Vec3::UnitZ()).toRotationMatrix()};
  near(blend_rotations(r0,r1,Vector::Constant(1,2))[0](0,0),-1);
  near(blend_rotations(r0,r1,Vector::Constant(1,-1))[0](1,0),-1);
  // Source orchestration: contact fixes object-relative palm; rest means both endpoints.
  std::array<HandTrajectoryInput,2> hands;
  for(auto&h:hands){h.world_palms={pose({.2,0,.4})};h.world_vertices={Points{{0,0,0}}};h.contact={1};}
  auto result=object_trajectory(relocated,SceneMap{},hands);
  near(result.hands[0].blend(0),1);near(result.hands[0].weight(0),1);
  near((result.hands[0].target[0]-result.hands[0].near[0]).norm(),0,1e-12);
  check(!result.hold,"single-frame rest hold");
  ObjectFeedbackInput disabled;
  invalid([&]{object_trajectory(relocated,SceneMap{},hands,{},std::span<const Vec3>{},std::array<Pose,1>{Pose::Identity()},{},&disabled);});
  // The rest rule uses original human poses, even when placement poses move.
  MeshClip moving{{pose({0,0,0}),pose({.1,0,0}),pose({.2,0,0})},{},{},30};
  moving.parts.push_back({cube,moving.object_poses});ObjectGeometry moving_geometry(moving);
  for(auto&h:hands){h.world_palms=moving.object_poses;h.world_vertices=std::vector<Points>(3,Points{{0,0,0}});h.contact={0,0,0};}
  const Points offsets(3,Vec3::Zero());const std::vector<Pose> stationary(3,Pose::Identity());
  auto no_override=object_trajectory(moving_geometry,SceneMap{},hands,{},offsets);
  check(!no_override.hold,"moving source erroneously held");
  auto override_result=object_trajectory(moving_geometry,SceneMap{},hands,{},offsets,{},stationary);
  auto feedback_result=object_trajectory(moving_geometry,SceneMap{},hands,{},offsets,stationary,stationary);
  check(override_result.hold && feedback_result.hold,"original human rest override ignored");
  for(int t=0;t<3;++t){near(override_result.object_poses[t](0,3),.1);near(override_result.stage1_parts[0][t](0,3),.1);near(feedback_result.stage1_parts[0][t](0,3),moving.object_poses[t](0,3));}
  std::cout<<"native hull/tree/smoothing/trajectory boundaries passed\n";
}catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}}
