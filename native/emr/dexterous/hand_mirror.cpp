#include "hand_mirror.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
namespace {
using V3=Eigen::Vector3d;using M3=Eigen::Matrix3d;
M3 product(const M3&a,const M3&b){M3 out;for(int i=0;i<3;++i)for(int j=0;j<3;++j){double s=0;for(int k=0;k<3;++k)s=std::fma(a(i,k),b(k,j),s);out(i,j)=s;}return out;}
V3 reflect(const V3& p){V3 out;for(int j=0;j<3;++j){double s=0;for(int k=0;k<3;++k)s=std::fma(p[k],k==j?(j==0?-1.:1.):0.,s);out[j]=s;}return out;}
M3 rotation(const V3&v){
 const double a=detail::scipy_norm3(v[0],v[1],v[2]);
 const double s=a<=1e-3?.5-a*a/48.+a*a*a*a/3840.:std::sin(a/2)/a;
 const double x=s*v[0],y=s*v[1],z=s*v[2],w=std::cos(a/2);
 const double x2=x*x,y2=y*y,z2=z*z,w2=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;
 M3 r;r<<x2-y2-z2+w2,2*(xy-zw),2*(xz+yw),2*(xy+zw),-x2+y2-z2+w2,2*(yz-xw),2*(xz-yw),2*(yz+xw),-x2-y2+z2+w2;return r;
}
V3 rotvec(const M3&r){auto q=scipy_orthogonal_quaternion(r);
 if(q[0]<0||(q[0]==0&&(q[1]<0||(q[1]==0&&(q[2]<0||(q[2]==0&&q[3]<0))))))q=-q;
 const double n=detail::scipy_norm3(q[1],q[2],q[3]),a=2*std::atan2(n,q[0]);
 const double s=a<=1e-3?2.+a*a/12.+7.*a*a*a*a/2880.:a/std::sin(a/2);return q.tail<3>()*s;
}
M3 world(){M3 m=M3::Identity();m(0,0)=-1.;return m;}
}
Eigen::MatrixXd hand_left_from_mirrored(const Eigen::MatrixXd&q,const std::string&robot,const std::vector<std::string>&names){
 if(q.cols()<6||!q.allFinite())throw std::invalid_argument("left hand: finite CARD trajectory required");
 M3 local=M3::Identity();if(robot=="sharpa_wave")local(1,1)=-1;else if(robot=="unitree_dex5")local(2,2)=-1;else throw std::invalid_argument("left hand: unsupported robot "+robot);
 Eigen::MatrixXd out=q;
 for(Eigen::Index t=0;t<q.rows();++t){out.block<1,3>(t,0)=reflect(q.block<1,3>(t,0).transpose()).transpose();out.block<1,3>(t,3)=rotvec(product(product(world(),rotation(q.block<1,3>(t,3).transpose())),local)).transpose();}
 if(robot=="unitree_dex5"){
  if(names.size()!=size_t(q.cols()-6))throw std::invalid_argument("left Dex5: joint_names required");
  for(const char* name:{"Roll_12R","Roll_21R","Roll_31R","Roll_41R","Roll_51R"}){const auto i=std::find(names.begin(),names.end(),name);if(i==names.end())throw std::invalid_argument(std::string("left Dex5: missing joint ")+name);out.col(6+std::distance(names.begin(),i))*=-1.;}
 }return out;
}
Eigen::Matrix3d hand_card_rotation(const Eigen::Vector3d&v){
 if(!v.allFinite())throw std::invalid_argument("hand rotation: nonfinite rotation vector");return rotation(v);
}
NativeHumanHandInput mirror_hand_scene(const NativeHumanHandInput& input){
 auto out=input;for(auto* points:{&out.motion.positions,&out.motion.rest_positions})for(auto&p:*points)p=reflect(p);
 out.motion.rest_up=reflect(out.motion.rest_up);
 for(auto&r:out.motion.rotations)r=product(product(world(),r),world());
 for(auto* frames:{&out.surface.vertices,&out.surface.normals})for(auto&fr:*frames)for(auto&p:fr)p=reflect(p);
 for(auto&f:out.surface.faces)std::swap(f[0],f[2]);
 out.motion.meta.set("mirrored",umr::Value::string("x"));return out;
}
HandContactSourceInput mirror_hand_contacts(const HandContactSourceInput& input){
 // Precomputed anchors belong to the same world frame as the raw bodies.
 if(input.anchors){auto raw=input;raw.anchors.reset();auto out=mirror_hand_contacts(raw);out.anchors=*input.anchors;
  for(auto& frame:*out.anchors)for(auto& a:frame){a.point=reflect(a.point);a.direction=reflect(a.direction);}return out;}
 auto out=input;for(auto&body:out.bodies){for(auto&p:body.mesh.vertices)p=reflect(p);for(auto&part:body.convex_parts)for(auto&p:part)p=reflect(p);for(auto&f:body.mesh.faces)std::swap(f[0],f[2]);for(auto&pose:body.poses){pose.block<3,3>(0,0)=product(product(world(),pose.block<3,3>(0,0)),world());pose.block<3,1>(0,3)=reflect(pose.block<3,1>(0,3));}}return out;
}
}
