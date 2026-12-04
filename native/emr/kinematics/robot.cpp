#include "robot.hpp"
#include <boost/property_tree/ptree.hpp>
#include <boost/property_tree/xml_parser.hpp>
#include <sstream>
#include <set>
#include <stdexcept>
#include <cmath>
namespace htmr::emr {
namespace {
Eigen::Vector3d cross_xla(const Eigen::Vector3d&a,const Eigen::Vector3d&b){return {std::fma(a[1],b[2],-a[2]*b[1]),std::fma(a[2],b[0],-a[0]*b[2]),std::fma(a[0],b[1],-a[1]*b[0])};}
Eigen::Matrix3d rotation_joint(double q,const Eigen::Vector3d&axis){
 auto a=axis.normalized().eval();double c=std::cos(q),s=std::sin(q),t=1-c,x=a[0],y=a[1],z=a[2];Eigen::Matrix3d R;R<<t*x*x+c,t*x*y-s*z,t*x*z+s*y,t*x*y+s*z,t*y*y+c,t*y*z-s*x,t*x*z-s*y,t*y*z+s*x,t*z*z+c;return R;
}
Eigen::Vector3d xyz(const std::string& s) { Eigen::Vector3d v; std::istringstream in(s); if(!(in>>v[0]>>v[1]>>v[2])) throw std::invalid_argument("invalid URDF xyz: "+s); return v; }
Eigen::Matrix3d rotation(const Eigen::Vector3d& a) {
  const double c3=cos(a[0]),c2=cos(a[1]),c1=cos(a[2]),s3=sin(a[0]),s2=sin(a[1]),s1=sin(a[2]);
  Eigen::Matrix3d R;R<<c1*c2,c1*s2*s3-c3*s1,s1*s3+c1*c3*s2,c2*s1,c1*c3+s1*s2*s3,c3*s1*s2-c1*s3,-s2,c2*s3,c2*c3;return R;
}
}
RobotKinematics RobotKinematics::from_urdf(const std::string& path,const std::vector<std::string>& order) {
  using boost::property_tree::ptree; ptree doc; read_xml(path,doc); RobotKinematics r; r.joint_order_=order;
  std::unordered_map<std::string,int> indices; for(size_t i=0;i<order.size();++i) if(!indices.emplace(order[i],i).second) throw std::invalid_argument("duplicate joint ordering");
  std::set<std::string> links,children,used; std::vector<RobotJoint> pending;
  for(const auto& [key,node]:doc.get_child("robot")) {
    if(key=="link") links.insert(node.get<std::string>("<xmlattr>.name"));
    if(key!="joint") continue;
    RobotJoint j; j.name=node.get<std::string>("<xmlattr>.name"); j.parent=node.get<std::string>("parent.<xmlattr>.link"); j.child=node.get<std::string>("child.<xmlattr>.link");
    std::string type=node.get<std::string>("<xmlattr>.type");
    if(type=="revolute"||type=="continuous") j.type=RobotJoint::Revolute;
    else if(type=="prismatic") j.type=RobotJoint::Prismatic;
    else if(type!="fixed") throw std::invalid_argument("unsupported URDF joint type: "+type);
    if(node.get_child_optional("mimic")) throw std::invalid_argument("mimic joints require explicit source-compatible reduction");
    j.origin.topRightCorner<3,1>()=xyz(node.get<std::string>("origin.<xmlattr>.xyz","0 0 0"));
    j.origin.topLeftCorner<3,3>()=rotation(xyz(node.get<std::string>("origin.<xmlattr>.rpy","0 0 0")));
    if(j.type!=RobotJoint::Fixed) {
      if(!indices.contains(j.name)) throw std::invalid_argument("joint missing from explicit ordering: "+j.name);
      j.actuator=indices.at(j.name); used.insert(j.name);
      j.axis=xyz(node.get<std::string>("axis.<xmlattr>.xyz","1 0 0"));
      if(j.axis.norm()==0) throw std::invalid_argument("zero joint axis"); j.axis.normalize();
      j.lower=node.get<double>("limit.<xmlattr>.lower",-INFINITY);j.upper=node.get<double>("limit.<xmlattr>.upper",INFINITY);j.velocity=node.get<double>("limit.<xmlattr>.velocity",INFINITY);
    }
    if(!children.insert(j.child).second) throw std::invalid_argument("multiple parents for URDF link"); pending.push_back(j);
  }
  if(used.size()!=order.size()) throw std::invalid_argument("ordering contains unknown or fixed joint");
  for(const auto& l:links) if(!children.contains(l)) {if(!r.root_.empty()) throw std::invalid_argument("multiple URDF roots");r.root_=l;}
  if(r.root_.empty()) throw std::invalid_argument("missing URDF root");
  std::set<std::string> visited{r.root_};
  while(!pending.empty()) { bool progress=false; for(auto it=pending.begin();it!=pending.end();) {
      if(visited.contains(it->parent)) { if(!links.contains(it->child)) throw std::invalid_argument("unknown child link"); visited.insert(it->child); r.child_joint_[it->child]=r.joints_.size();r.joints_.push_back(*it);it=pending.erase(it);progress=true;} else ++it;
    } if(!progress) throw std::invalid_argument("disconnected or cyclic URDF"); }
  return r;
}
RobotPose RobotKinematics::forward(const Eigen::VectorXd& q) const {
  if(q.size()!=nq()||!q.allFinite()) throw std::invalid_argument("invalid robot configuration");
  // Frax normalizes the quaternion on every matrix conversion.
  Eigen::Quaterniond quat(q[3],q[4],q[5],q[6]); if(quat.norm()==0) throw std::invalid_argument("zero root quaternion"); const double norm=std::sqrt(std::fma(q[6],q[6],std::fma(q[5],q[5],std::fma(q[3],q[3],q[4]*q[4]))));quat.w()=q[3]/norm;quat.x()=q[4]/norm;quat.y()=q[5]/norm;quat.z()=q[6]/norm;
  RobotPose p; p.root_position=q.head<3>();const double w=quat.w(),x=quat.x(),y=quat.y(),z=quat.z();p.root_rotation<<std::fma(-2*z,z,std::fma(-2*y,y,1.)),std::fma(2*x,y,-2*z*w),std::fma(2*x,z,2*y*w),std::fma(2*x,y,2*z*w),std::fma(-2*z,z,std::fma(-2*x,x,1.)),std::fma(2*y,z,-2*x*w),std::fma(2*x,z,-2*y*w),std::fma(2*y,z,2*x*w),std::fma(-2*y,y,std::fma(-2*x,x,1.));Eigen::Matrix4d base=Eigen::Matrix4d::Identity();base.topLeftCorner<3,3>()=p.root_rotation;base.topRightCorner<3,1>()=p.root_position;p.links[root_]=base;
  for(const auto& j:joints_) { Eigen::Matrix4d motion=Eigen::Matrix4d::Identity(); if(j.type==RobotJoint::Revolute) motion.topLeftCorner<3,3>()=rotation_joint(q[7+j.actuator],j.axis);else if(j.type==RobotJoint::Prismatic) motion.topRightCorner<3,1>()=j.axis*q[7+j.actuator];
    Eigen::Matrix4d world=p.links.at(j.parent)*(j.origin*motion);p.links[j.child]=world;p.joints.push_back(world); }
  return p;
}
Eigen::Matrix4d RobotKinematics::frame(const RobotPose& p,const std::string& name,const Eigen::Matrix4d& local) const { return p.links.at(name)*local; }
Eigen::MatrixXd RobotKinematics::jacobian(const RobotPose& p,const std::string& name,const Eigen::Vector3d& local) const {
  const auto& tf=p.links.at(name);Eigen::Vector3d pos=tf.topRightCorner<3,1>();Eigen::MatrixXd J=Eigen::MatrixXd::Zero(6,nv());J.topLeftCorner<3,3>().setIdentity();
  for(int k=0;k<3;++k) {Eigen::Vector3d axis=p.root_rotation.col(k);J.block<3,1>(0,3+k)=cross_xla(axis,pos-p.root_position);J.block<3,1>(3,3+k)=axis;}
  std::string cursor=name;while(cursor!=root_) {auto idx=child_joint_.at(cursor);const auto& j=joints_[idx];if(j.actuator>=0) {Eigen::Vector3d axis=p.joints[idx].topLeftCorner<3,3>()*j.axis;if(j.type==RobotJoint::Revolute) {J.block<3,1>(0,6+j.actuator)=cross_xla(axis,pos-p.joints[idx].topRightCorner<3,1>());J.block<3,1>(3,6+j.actuator)=axis;}else J.block<3,1>(0,6+j.actuator)=axis;}cursor=j.parent;}
  // Frax computes every joint contribution then multiplies by its ancestor
  // mask; retain signed zeros for non-ancestors instead of zero-filling.
  std::set<std::string> ancestors;std::string ancestor=name;
  while(ancestor!=root_){ancestors.insert(ancestor);ancestor=joints_[child_joint_.at(ancestor)].parent;}
  for(size_t idx=0;idx<joints_.size();++idx){const auto&j=joints_[idx];if(j.actuator<0||ancestors.contains(j.child))continue;
   Eigen::Vector3d axis=p.joints[idx].topLeftCorner<3,3>()*j.axis;
   Eigen::Vector3d linear=j.type==RobotJoint::Revolute?cross_xla(axis,pos-p.joints[idx].topRightCorner<3,1>()):axis;
   for(int k=0;k<3;++k){J(k,6+j.actuator)=0.*linear[k];J(k+3,6+j.actuator)=0.*(j.type==RobotJoint::Revolute?axis[k]:0.);}
  }
  // Frax shifts an origin Jacobian, rather than recomputing lever arms.
  // XLA CPU vector lanes and scalar tail use opposite FMA contractions.
  if(!local.isZero(0.)){
    Eigen::Vector3d offset;for(int k=0;k<3;++k)offset[k]=(tf(k,0)*local[0]+tf(k,1)*local[1])+tf(k,2)*local[2];
    for(int col=0;col<nv();++col){const Eigen::Vector3d angular=J.block<3,1>(3,col);for(int k=0;k<3;++k){const int a=(k+1)%3,b=(k+2)%3;J(k,col)=col<(nv()/4)*4 ? J(k,col)-std::fma(angular[b],offset[a],-angular[a]*offset[b]) : J(k,col)+std::fma(angular[a],offset[b],-angular[b]*offset[a]);}}
  }
  return J;
}
Eigen::VectorXd RobotKinematics::lower_limits() const {Eigen::VectorXd x(joint_order_.size());for(const auto& j:joints_)if(j.actuator>=0)x[j.actuator]=j.lower;return x;}
Eigen::VectorXd RobotKinematics::upper_limits() const {Eigen::VectorXd x(joint_order_.size());for(const auto& j:joints_)if(j.actuator>=0)x[j.actuator]=j.upper;return x;}
Eigen::VectorXd RobotKinematics::velocity_limits() const {Eigen::VectorXd x(joint_order_.size());for(const auto& j:joints_)if(j.actuator>=0)x[j.actuator]=j.velocity;return x;}
}
