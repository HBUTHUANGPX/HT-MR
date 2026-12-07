#include "hand_labels.hpp"
#include "emr/hoi/mano.hpp"
#include <algorithm>
#include <numeric>
namespace htmr::emr {
namespace {
using V=Eigen::Vector3d;
void need(bool b,const char*s){if(!b)throw std::invalid_argument(s);}
V unit(const V&v){return v/std::max(v.norm(),1e-12);}
}
NativeHumanHandInput make_native_hand_input(const std::vector<HandKeypoints>&kp,std::vector<HandPoints> vertices,std::vector<Eigen::Vector3i>faces,const HandSurfaceLabels&labels,double fps){
 need(!kp.empty()&&kp.size()==vertices.size(),"hand keypoint/surface frames differ");
 NativeHumanHandInput out;out.surface.vertices=std::move(vertices);out.surface.faces=std::move(faces);out.surface.regions=labels.regions;out.surface.palmar=labels.palmar;out.surface.apex_vertices=labels.apex_vertices;
 auto&m=out.motion;m.human_model="hand-surface";m.fps=fps;m.parents.resize(21,-1);
 for(int k=0;k<21;++k){out.mapping.joints[k]="keypoint_"+std::to_string(k);m.joint_names.push_back(out.mapping.joints[k]);m.rest_positions.push_back(kp[0][k]);}
 for(auto&frame:kp)for(auto&p:frame){m.positions.push_back(p);m.rotations.push_back(Eigen::Matrix3d::Identity());}
 out.body_vertex_ids.resize(out.surface.regions.size());std::iota(out.body_vertex_ids.begin(),out.body_vertex_ids.end(),0);m.validate();return out;
}
HandSurfaceLabels label_mano_hand_surface(const HandPoints&v,const HandKeypoints&kp,const std::vector<Eigen::Vector3i>&faces,const std::vector<int>&part,const std::string&side){
 need(side=="right"||side=="left","invalid hand side");need(!v.empty()&&v.size()==part.size(),"skinning part size");
 HandSurfaceLabels labels;labels.regions.resize(v.size());labels.palmar.resize(v.size());
 V forward=unit(kp[9]-kp[0]),across=kp[17]-kp[5];across=unit(across-across.dot(forward)*forward);Eigen::Matrix3d W;W.col(0)=forward;W.col(1)=across;W.col(2)=forward.cross(across);
 Eigen::Matrix<double,4,3>knuckles;for(int f=0;f<4;++f)knuckles.row(f)=(W.transpose()*(kp[5+4*f]-kp[0])).transpose();
 std::array<int,4>order{0,1,2,3};std::sort(order.begin(),order.end(),[&](int a,int b){return knuckles(a,1)<knuckles(b,1);});
 const int finger[5]={1,2,4,3,0};
 for(size_t i=0;i<v.size();++i){need(part[i]>=0&&part[i]<16,"MANO requires 16 skinning parts");if(part[i]){labels.regions[i]=3*finger[(part[i]-1)/3]+(part[i]-1)%3;continue;}
  V p=W.transpose()*(v[i]-kp[0]);double front=knuckles(order[0],0);
  if(p[1]>=knuckles(order[3],1))front=knuckles(order[3],0);else for(int j=0;j<3;++j){int a=order[j],b=order[j+1];if(p[1]>=knuckles(a,1)&&p[1]<knuckles(b,1)){front=knuckles(a,0)+(p[1]-knuckles(a,1))*(knuckles(b,0)-knuckles(a,0))/(knuckles(b,1)-knuckles(a,1));break;}}
  labels.regions[i]=p[1]>=.5*(knuckles(2,1)+knuckles(3,1))?17:p[0]>=.75*front?16:15;
 }
 HandPoints normals(v.size(),V::Zero());for(auto&f:faces){for(int j=0;j<3;++j)need(f[j]>=0&&f[j]<int(v.size()),"hand face index");V n=(v[f[1]]-v[f[0]]).cross(v[f[2]]-v[f[0]]);for(int j=0;j<3;++j)normals[f[j]]+=n;}
 for(auto&n:normals)n=unit(n);double sign=side=="right"?1.:-1.;std::array<V,18>ref;
 for(int r=0;r<15;++r){int k=1+4*(r/3)+r%3;ref[r]=unit(sign*(-across).cross(unit(kp[k+1]-kp[k])));}for(int r=15;r<18;++r)ref[r]=sign*W.col(2);
 V toward=unit(kp[5]-kp[2]);for(int j=0;j<3;++j){V axis=unit(kp[j+2]-kp[j+1]),d=sign*W.col(2)+.5*toward;ref[j]=unit(d-d.dot(axis)*axis);}
 for(size_t i=0;i<v.size();++i)labels.palmar[i]=normals[i].dot(ref[labels.regions[i]])>.3;
 // The reference labels choose the apex after the region-normal averaging step.
 auto rest=make_native_hand_input({kp},{v},faces,labels);rest.surface.normals={normals};rest.surface.apex_vertices.reset();
 auto prepared=prepare_human_hand(rest.motion,rest.surface,rest.mapping,side);
 labels.apex_vertices=*prepared.surface.apex_vertices;return labels;
}
}
namespace htmr::emr {
NativeHumanHandInput mano_hand_input(const hoi::NativeManoSequence&sequence,const hoi::NativeManoRest&rest,double fps){
 if(sequence.faces!=rest.faces||sequence.skinning_part!=rest.skinning_part)
   throw std::invalid_argument("MANO sequence and label model topology differ");
 auto labels=label_mano_hand_surface(rest.vertices,rest.keypoints,rest.faces,rest.skinning_part,sequence.right?"right":"left");
 return make_native_hand_input(sequence.keypoints,sequence.vertices,sequence.faces,labels,fps);
}
}
