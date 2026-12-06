#include "robot.hpp"
#include <cassert>
#include <cstring>
#include <fstream>
#include <filesystem>
#include <iostream>
using namespace htmr::emr;
int main() {
 auto path=std::filesystem::temp_directory_path()/"htmr-emr-kinematics-test.urdf";
 {std::ofstream f(path);f<<R"(<robot name="test"><link name="base"/><link name="arm"/><link name="tip"/><link name="slider"/><joint name="hinge" type="revolute"><parent link="base"/><child link="arm"/><origin xyz="1 0 0" rpy="0 0 0.3"/><axis xyz="0 0 1"/><limit lower="-2" upper="2" velocity="3"/></joint><joint name="fixed" type="fixed"><parent link="arm"/><child link="tip"/><origin xyz="1 0 0"/></joint><joint name="slide" type="prismatic"><parent link="base"/><child link="slider"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" velocity="2"/></joint></robot>)";}
 auto robot=RobotKinematics::from_urdf(path.string(),{"hinge","slide"});assert(robot.nq()==9&&robot.nv()==8);
 Eigen::VectorXd q=Eigen::VectorXd::Zero(9);q[3]=1;q[7]=0.2;q[8]=0.4;auto pose=robot.forward(q);
 assert((pose.links.at("tip").topRightCorner<3,1>()-Eigen::Vector3d(1+cos(0.5),sin(0.5),0)).norm()<1e-14);
 assert(robot.velocity_limits()[0]==3);assert(robot.lower_limits()[1]==-1);
 auto rot=Eigen::Quaterniond(Eigen::AngleAxisd(.7,Eigen::Vector3d(1,2,3).normalized()));q.segment<4>(3)<<rot.w(),rot.x(),rot.y(),rot.z();q.head<3>()<<.3,-.4,.8;
 pose=robot.forward(q);
 for(const auto& name:{"base","tip","slider"}) {
  Eigen::Vector3d local(.2,.3,-.1);auto J=robot.jacobian(pose,name,local);
  auto fresh=robot.forward(q);auto uncached=robot.jacobian(fresh,robot.link_id(name),local);
  auto repeated=robot.jacobian(pose,robot.link_id(name),local);
  assert(std::memcmp(J.data(),uncached.data(),J.size()*sizeof(double))==0);
  assert(std::memcmp(J.data(),repeated.data(),J.size()*sizeof(double))==0);
  for(int i=0;i<robot.nv();++i) {
   const double h=1e-6;auto qp=q,qm=q;
   if(i<3){qp[i]+=h;qm[i]-=h;}
   else if(i<6) {Eigen::Vector3d axis=Eigen::Vector3d::Zero();axis[i-3]=1;auto ap=rot*Eigen::Quaterniond(Eigen::AngleAxisd(h,axis));auto am=rot*Eigen::Quaterniond(Eigen::AngleAxisd(-h,axis));qp.segment<4>(3)<<ap.w(),ap.x(),ap.y(),ap.z();qm.segment<4>(3)<<am.w(),am.x(),am.y(),am.z();}
   else{qp[i+1]+=h;qm[i+1]-=h;}
   auto plus=robot.forward(qp).links.at(name),minus=robot.forward(qm).links.at(name);
   Eigen::Vector3d dp=((plus.topLeftCorner<3,3>()*local+plus.topRightCorner<3,1>())-(minus.topLeftCorner<3,3>()*local+minus.topRightCorner<3,1>()))/(2*h);
   assert((dp-J.block<3,1>(0,i)).norm()<5e-10);
   Eigen::Matrix3d w=((plus.topLeftCorner<3,3>()-minus.topLeftCorner<3,3>())/(2*h))*pose.links.at(name).topLeftCorner<3,3>().transpose();
   assert((Eigen::Vector3d(w(2,1),w(0,2),w(1,0))-J.block<3,1>(3,i)).norm()<5e-10);
  }
 }
 std::filesystem::remove(path);std::cout<<"quaternion-base FK and all Jacobian columns verified\n";
}
