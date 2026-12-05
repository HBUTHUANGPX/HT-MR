#include "head_fit.hpp"
#include <cmath>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
using namespace htmr::emr::hoi;
void check(bool v, const char* message) { if (!v) throw std::runtime_error(message); }
void near(double a, double b, double tol = 1e-11) { check(std::isfinite(a) && std::abs(a-b) <= tol, "numeric mismatch"); }
template<class F> void invalid(F f) { bool caught=false; try { f(); } catch (const std::invalid_argument&) { caught=true; } check(caught,"invalid input accepted"); }
NormalBlock block(int n) { return {Matrix::Zero(n,n),Vector::Zero(n)}; }
Pose pose(Vec3 p) { Pose x=Pose::Identity(); x.block<3,1>(0,3)=p; return x; }
void test_rows() {
  // Catches radians/degrees and RHS sign errors; disabling must not clear existing blocks.
  auto b=block(4); Vector y=Vector::Zero(4); y(1)=.1;
  add_knee_rows(b,y,{1,3},Eigen::Vector2d(.2,.3),1.);
  near(b.H(1,1),3282.806350011744); near(b.g(1),328.2806350011744);
  Matrix old=b.H; add_knee_rows(b,y,{1,3},{0,0},0); check(b.H==old,"disabled knee rows changed H");
  Matrix J(2,4); J<<1,2,0,0,0,1,0,3;
  b=block(4); add_hip_centre_rows(b,{2,3},J,{1,5},2);
  near(b.H(1,1),20); near(b.g(1),0); near(b.g(3),24);
  // The sagittal projection must remove valgus, and source degeneracy gives pi/2, not zero.
  near(sagittal_flexion({0,0,0},{1,0,-1},{0,0,-2},{1,0,0}),0);
  near(sagittal_flexion({0,0,0},{0,0,-1},{0,1,-1},{1,0,0}),std::acos(-1.)/2);
  near(sagittal_flexion({0,0,0},{0,0,0},{0,0,0},{0,0,0}),std::acos(-1.)/2);
  std::vector<KneeFrame> k(3); for(auto& f:k) for(int s=0;s<2;++s) { f.hip[s]={double(s),0,0}; f.knee[s]=f.hip[s]+Vec3(0,0,-1); f.ankle[s]=f.hip[s]+Vec3(0,0,-2); f.hip_lateral[s]=Vec3::Zero(); }
  Matrix theta=human_knee_flexion(k,2,{.1,.2},{1,1}); near(theta(0,0),.12); near(theta(2,1),.22);
  check(human_knee_flexion({},2).rows()==0,"empty knee sequence");
  // Rank-six palm leaves only column six free. Wrong palm ordering or projection leaks elsewhere.
  ElbowFrame f; ArmColumns cols{};
  for(int s=0;s<2;++s) { for(int j=0;j<7;++j)cols[s][j]=s*7+j;
    f.arms[s].shoulder=Vec3::Zero(); f.arms[s].elbow={1,0,0};
    f.arms[s].shoulder_jacobian=Matrix::Zero(3,14); f.arms[s].elbow_jacobian=Matrix::Zero(3,14);
    f.arms[s].elbow_jacobian(1,s*7+6)=2;
    f.palm_jacobians[1-s]=Matrix::Zero(6,14); f.palm_jacobians[1-s].block(0,s*7,6,6).setIdentity(); }
  b=block(14); add_elbow_rows(b,f,cols,{Vec3(0,1,0),Vec3(1,0,0)},{3,0});
  near(b.H(6,6),36); near(b.g(6),18); near(b.H.trace(),36);
  // Length derivative: radial J must be removed when target equals the current segment direction.
  f.arms[0].elbow_jacobian(0,6)=7;
  b=block(14); add_elbow_rows(b,f,cols,{Vec3(1,0,0),Vec3(1,0,0)},{3,0}); near(b.H(6,6),36); near(b.g.norm(),0);
  ElbowSchedule config{2,.25,.5,2,1,3};
  auto w=elbow_weights(config,{0,1},.5); near(w(0),150); near(w(1),37.5);
  b=block(14); add_scheduled_elbow_rows(b,f,cols,{Vec3(0,1,0),Vec3(0,1,0)},{1,1},config,1,5); near(b.H.norm(),0);
  add_scheduled_elbow_rows(b,f,cols,{Vec3(0,1,0),Vec3(0,1,0)},{1,1},config,4,5); near(b.g.norm(),0); check(b.H.norm()>0,"hold lost stiffness");
  invalid([&]{ palm_null_vector(Matrix::Zero(5,7)); });
  invalid([&]{ auto bad=cols; bad[0][1]=bad[0][0]; add_elbow_rows(b,f,bad,{Vec3::Zero(),Vec3::Zero()},{1,1}); });
}
void test_objects() {
  ObjectClip c; c.object_poses={pose({2,3,1})};
  c.parts={{{Vec3(-1,0,-.5),Vec3(1,0,.5)},c.object_poses}};
  SceneMap s{.5,{0,0,0}};
  auto d=place_object(c,s); near(d[0].x(),-1); near(d[0].y(),-1.5); near(d[0].z(),-.25);
  // Real object extent must NOT be scaled. Exactly touching floor must not receive lift_margin.
  c.object_poses={pose({0,0,.5})}; c.parts[0].poses=c.object_poses;
  near(place_object(c,s)[0].z(),0);
  c.object_poses={pose({0,0,.4})}; c.parts[0].poses=c.object_poses;
  near(place_object(c,s)[0].z(),.1005);
  auto shifted=moved(c.object_poses,std::array<Vec3,1>{Vec3(0,0,2)}); near(shifted[0](2,3),2.4);
  // Table top is computed at frame zero; footprint inclusive and tested in table-local coordinates.
  c.table=Table{{{-1,-1,0},{1,1,.1}}, {pose({0,0,1})}};
  Points query{{.5,.5,0},{.50001,0,0}}; // support queries must match clip frame count
  invalid([&]{support_heights(c,s,query);});
  query.resize(1); near(support_heights(c,s,query)(0),.55);
  c.table.reset();
  // No lift for a sub-nanometre penetration; strict threshold is source behavior.
  c.parts[0].support_vertices={Vec3(0,0,0)};c.parts[0].poses={pose({0,0,-.5e-9})};
  near(support_lift(c,SceneMap{},{})(0),0);
  c.parts[0].poses={pose({0,0,-2e-9})};near(support_lift(c,SceneMap{},{})(0),.000500002);
  // Tied minima retain the first vertex, then the first part; their x/y selects support.
  c.parts[0].support_vertices={{3,0,0},{-3,0,0}};c.parts[0].poses={Pose::Identity()};
  c.parts.push_back({{{-4,0,0}},{Pose::Identity()}});near(lowest_vertices(c)[0].x(),3);
  invalid([&]{rotated_clip(c,std::array<Pose,1>{Pose::Identity()});});
  c.parts.resize(1);const auto rotated=rotated_clip(c,std::array<Pose,1>{pose({1,2,3})});
  near(rotated.parts[0].poses[0](1,3),2);near(rotated.object_poses[0](2,3),3.4);
  near(rotated.parts[0].support_vertices[0].x(),3);
  invalid([&]{ SceneMap::from_clip_params(1,2,0); });
  ObjectClip empty; check(place_object(empty,s).empty(),"empty placement");
  invalid([&]{ auto broken=c; broken.parts.clear(); place_object(broken,s); });
  // Rest run uses BOTH endpoints of a slow edge and offsets from the whole run mean.
  c.object_poses={pose({0,0,0}),pose({1,0,0}),pose({1,0,0}),pose({2,0,0})};
  std::vector<Pose> rob{pose({0,0,0}),pose({3,0,0}),pose({5,0,0}),pose({9,0,0})};
  auto hold=rest_hold(c,rob,.1,1); check(hold && hold->runs==1 && hold->frames==2,"rest endpoints");
  near(hold->offsets[0].x(),.5); near(hold->offsets[1].x(),1); near(hold->offsets[2].x(),-1); near(hold->offsets[3].x(),-.5);
  check(!rest_hold(c,rob,0),"strict speed comparison");
  near(distance_blend(.05,.02,.08),.5); near(distance_blend(INFINITY,.02,.08),0);
  auto blend=contact_blend(std::array<unsigned char,5>{0,0,1,0,0},1);
  near(blend(0),0); near(blend(1),.5); near(blend(2),1); near(blend(4),0);
}
void test_head() {
  StandardHead stdh{{{"head",{0,1,0}}, {"left_eye",{1,1,1}}, {"right_eye",{-1,1,1}}}, {-1,0,-1},{1,2,1},1};
  Points mesh{{0,0,0},{2,4,6}}; auto fitted=fit_head_points(mesh,stdh);
  near(fitted.at("head").x(),2); near(fitted.at("head").y(),4); near(fitted.at("head").z(),6); // no populated slice: first cut leaves only upper point
  auto labels=head_landmarks(fitted,{{"head",{7,8,9}}});near(labels.at("head").x(),7);near(labels.at("left_eye").x(),2);
  auto p=human_head_points(stdh,std::array<std::string,2>{"head","left_eye"},{3,4,5},
    Eigen::AngleAxisd(std::acos(-1.)/2,Vec3::UnitZ()).toRotationMatrix(),{0,0,0},{1,0,2},{-1,0,2});
  near((p[0]-Vec3(3,4,5)).norm(),0);near((p[1]-Vec3(3,6,7)).norm(),0);
  invalid([&]{fit_head_points({},stdh);});
  stdh.eye_distance=0;invalid([&]{human_head_points(stdh,std::array<std::string,1>{"head"},Vec3::Zero(),Mat3::Identity(),Vec3::Zero(),Vec3::Zero(),Vec3::Zero());});
}
void test_kinematics(const std::filesystem::path& fixtures) {
  std::ifstream input(fixtures/"joint_order.txt");std::vector<std::string> names;std::string name;
  while(input>>name)names.push_back(name);check(names.size()==29,"G1 joint order fixture unavailable");
  const auto robot=RobotKinematics::from_urdf((fixtures/"g1_29dof_rev_1_0.urdf").string(),names);
  std::vector<int> active(robot.nv());for(int i=0;i<robot.nv();++i)active[i]=i;
  // Column mapping follows active order, not actuator order.
  std::swap(active[6],active.back());const auto arms=arm_columns(names,active);const auto knees=knee_columns(names,active);
  check(names[active[arms[0][0]]-6]=="left_shoulder_pitch_joint","arm active mapping");
  check(names[active[knees[1]]-6]=="right_knee_joint","knee active mapping");
  invalid([&]{knee_columns(names,std::span<const int>(active.data(),6));});
  Vector q=Vector::Zero(robot.nq());q.head<3>()<<.2,-.3,.8;
  const Eigen::Quaterniond rotation(Eigen::AngleAxisd(.4,Vec3(1,2,3).normalized()));q.segment<4>(3)<<rotation.w(),rotation.x(),rotation.y(),rotation.z();
  for(int i=7;i<q.size();++i)q(i)=.15*std::sin(i);
  const auto current=robot.forward(q);const std::array<std::string,2> hips{"left_hip_pitch_link","right_hip_pitch_link"};
  const auto hc=hip_centre(robot,current,hips,active);
  // Finite-difference every native velocity column, including quaternion body angular velocity.
  for(int column=0;column<robot.nv();++column){const int v=active[column];const double eps=1e-6;Vector qp=q,qm=q;
    if(v<3){qp(v)+=eps;qm(v)-=eps;}else if(v<6){Vec3 axis=Vec3::Zero();axis(v-3)=1;const auto rp=rotation*Eigen::Quaterniond(Eigen::AngleAxisd(eps,axis));const auto rm=rotation*Eigen::Quaterniond(Eigen::AngleAxisd(-eps,axis));qp.segment<4>(3)<<rp.w(),rp.x(),rp.y(),rp.z();qm.segment<4>(3)<<rm.w(),rm.x(),rm.y(),rm.z();}
    else{qp(v+1)+=eps;qm(v+1)-=eps;}
    const Eigen::Vector2d numerical=(hip_centre(robot,robot.forward(qp),hips,active).position-hip_centre(robot,robot.forward(qm),hips,active).position)/(2*eps);
    near((numerical-hc.jacobian.col(column)).norm(),0,2e-9);
  }
  // Random full-rank palm block: unit vector must annihilate all six rows.
  Matrix palm(6,7);for(int i=0;i<6;++i)for(int j=0;j<7;++j)palm(i,j)=std::sin(1+i*7+j)+(i==j?2.:0.);
  auto n=palm_null_vector(palm);near(n.norm(),1);near((palm*n).norm(),0);
  const Vec3 s(.1,.2,-.1),e(.4,.3,.8),target=Vec3(1,2,1).normalized();Matrix j(3,7);
  for(int r=0;r<3;++r)for(int c=0;c<7;++c)j(r,c)=std::cos(1+r*7+c);
  const Vec3 numerical=(elbow_residual(s,e+1e-6*j*n,target)-elbow_residual(s,e-1e-6*j*n,target))/(2e-6);
  const Vec3 analytical=(Mat3::Identity()-target*unit(e-s).transpose())*j*n;
  near((numerical-analytical).norm(),0,2e-9);
  // Rank deficiency remains a one-vector projection; backend parity is tested separately.
  palm.row(5)=palm.row(4);n=palm_null_vector(palm);near((palm*n).norm(),0);near(n.norm(),1);
}
int main(int argc,char**argv) { try { check(argc==2,"usage: test_hoi kinematics-fixtures");test_rows(); test_objects();test_head();test_kinematics(argv[1]);std::cout<<"HOI formulas, boundaries and all 35 G1 hip-centre Jacobian columns passed\n"; } catch(const std::exception& e) { std::cerr<<"FAIL: "<<e.what()<<'\n'; return 1; } }
