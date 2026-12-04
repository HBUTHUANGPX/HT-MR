#include "soma.hpp"
#include "poses.hpp"
#include "umr/array.hpp"
#include "umr/unicode.hpp"
#include <cmath>
#include <cstring>
#include <stdexcept>
namespace htmr::emr {
const std::vector<std::string>& soma_joint_names(){static const auto names=[](){std::vector<std::string> n{"Hips","Spine1","Spine2","Chest","Neck1","Neck2","Head","HeadEnd","Jaw","LeftEye","RightEye","LeftShoulder","LeftArm","LeftForeArm","LeftHand"};auto hand=[&](const std::string&s){for(std::string f:{"Thumb","Index","Middle","Ring","Pinky"}){for(int k=1;k<=(f=="Thumb"?3:4);++k)n.push_back(s+"Hand"+f+std::to_string(k));n.push_back(s+"Hand"+f+"End");}};hand("Left");for(std::string s:{"RightShoulder","RightArm","RightForeArm","RightHand"})n.push_back(s);hand("Right");for(std::string s:{"LeftLeg","LeftShin","LeftFoot","LeftToeBase","LeftToeEnd","RightLeg","RightShin","RightFoot","RightToeBase","RightToeEnd"})n.push_back(s);return n;}();return names;}
const std::vector<int>& soma_parents(){static const std::vector<int> p{-1,0,1,2,3,4,5,6,6,6,6,3,11,12,13,14,15,16,17,14,19,20,21,22,14,24,25,26,27,14,29,30,31,32,14,34,35,36,37,3,39,40,41,42,43,44,45,42,47,48,49,50,42,52,53,54,55,42,57,58,59,60,42,62,63,64,65,0,67,68,69,70,0,72,73,74,75};return p;}
namespace {
const umr::Array* find(const umr::Cache& c,const std::string&k){for(auto&[n,a]:c)if(n==k)return &a;return nullptr;}
const umr::Array& field(const umr::Cache&c,const std::string&k){auto*a=find(c,k);if(!a)throw std::invalid_argument("SOMA missing field: "+k);return *a;}
std::string str(const umr::Cache&c,const std::string&k,std::string fallback){auto*a=find(c,k);return a?umr::unicode_scalar_text(*a):fallback;}
double number(const umr::Array&a,size_t i=0){if(a.dtype=="<f8"){double v;std::memcpy(&v,a.data+i*8,8);return v;}if(a.dtype=="<f4"){float v;std::memcpy(&v,a.data+i*4,4);return v;}if(a.dtype=="<i8"){int64_t v;std::memcpy(&v,a.data+i*8,8);return static_cast<double>(v);}if(a.dtype=="<i4"){int32_t v;std::memcpy(&v,a.data+i*4,4);return v;}if(a.dtype=="|b1"||a.dtype=="|u1")return std::to_integer<unsigned char>(a.data[i]);throw std::invalid_argument("unsupported SOMA numeric dtype: "+a.dtype);}
double native_sin(double x){double (*volatile fn)(double)=std::sin;return fn(x);} double native_cos(double x){double (*volatile fn)(double)=std::cos;return fn(x);}
Eigen::Matrix3d rotvec(const Eigen::Vector3d&v){
#pragma clang fp contract(on)
double angle=std::sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);double scale=angle<=1e-3?.5-angle*angle/48+angle*angle*angle*angle/3840:native_sin(angle/2)/angle;double x=scale*v[0],y=scale*v[1],z=scale*v[2],w=native_cos(angle/2);double x2=x*x,y2=y*y,z2=z*z,w2=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;Eigen::Matrix3d R;R<<x2-y2-z2+w2,2*(xy-zw),2*(xz+yw),2*(xy+zw),-x2+y2-z2+w2,2*(yz-xw),2*(xz-yw),2*(yz+xw),-x2-y2+z2+w2;return R;}
}
HumanMotion load_prepared_soma_npz(const std::filesystem::path&path,const std::filesystem::path&data_root,const std::filesystem::path&repository_root){
 auto c=umr::load_cache(path);for(auto&[k,a]:c)a=umr::contiguous_array(a);
 auto&names=field(c,"joint_names");if(names.shape!=std::vector<size_t>{77})throw std::invalid_argument("SOMA requires 77 joint names");
 for(size_t i=0;i<77;++i){auto s=names;s.shape={};s.strides={};s.data+=i*s.itemsize;s.nbytes=s.itemsize;if(umr::unicode_scalar_text(s)!=soma_joint_names()[i])throw std::invalid_argument("joints are not the 77 public SOMA joints");}
 if(auto*a=find(c,"absolute_pose");a&&number(*a)!=0)throw std::invalid_argument("absolute poses are not supported");
 const bool matrix_input=str(c,"rotation_repr","rotvec")=="matrix";
 const auto&poses=field(c,"poses");if((!matrix_input&&(poses.shape.size()!=3||poses.shape[1]!=77||poses.shape[2]!=3))||(matrix_input&&(poses.shape.size()!=4||poses.shape[1]!=77||poses.shape[2]!=3||poses.shape[3]!=3)))throw std::invalid_argument("SOMA poses shape must match rotation representation");
 const auto&transl=field(c,"transl");if(transl.shape!=std::vector<size_t>{poses.shape[0],3})throw std::invalid_argument("SOMA translation shape");
 if(!find(c,"rest_joints"))throw std::invalid_argument("native SOMA identity evaluation not implemented; prepared rest_joints required");
 const auto&rest=field(c,"rest_joints");if(rest.shape!=std::vector<size_t>{77,3})throw std::invalid_argument("SOMA rest shape");
 auto unit=str(c,"unit","meters");double scale=unit=="meters"?1.:unit=="centimeters"?.01:unit=="millimeters"?.001:0.;if(!scale)throw std::invalid_argument("unknown SOMA unit");
 auto up=str(c,"up","y");if(up!="y"&&up!="z")throw std::invalid_argument("invalid SOMA up axis");
 HumanMotion out;out.human_model="soma";out.joint_names=soma_joint_names();out.parents=soma_parents();if(auto*p=find(c,"joint_parents")){if(p->shape!=std::vector<size_t>{77})throw std::invalid_argument("SOMA parents shape");for(size_t j=0;j<77;++j)out.parents[j]=static_cast<int>(number(*p,j));}
 out.rest_ground=number(field(c,"rest_ground_y"));if(auto*f=find(c,"fps"))out.fps=number(*f);
 for(size_t j=0;j<77;++j){if(out.parents[j]>=static_cast<int>(j))throw std::invalid_argument("SOMA parents must precede children");out.rest_positions.push_back({number(rest,j*3),number(rest,j*3+1),number(rest,j*3+2)});}
 out.positions.resize(poses.shape[0]*77);out.rotations.resize(out.positions.size());
 for(size_t t=0;t<poses.shape[0];++t)for(size_t j=0;j<77;++j){auto i=t*77+j;Eigen::Vector3d v;if(matrix_input){Eigen::Matrix3d local;for(int a=0;a<3;++a)for(int b=0;b<3;++b)local(a,b)=number(poses,i*9+a*3+b);auto q=scipy_orthogonal_quaternion(local);if(q[0]<0.||(q[0]==0.&&(q[1]<0.||(q[1]==0.&&(q[2]<0.||(q[2]==0.&&q[3]<0.))))))q=-q;double norm=std::sqrt(std::fma(q[3],q[3],std::fma(q[1],q[1],q[2]*q[2])));double angle=2.*std::atan2(norm,q[0]);double scale=angle<=1e-3?2.+angle*angle/12.+7.*angle*angle*angle*angle/2880.:angle/native_sin(angle/2.);v=scale*q.tail(3);}else v={number(poses,i*3),number(poses,i*3+1),number(poses,i*3+2)};auto R=rotvec(v);int p=out.parents[j];if(p<0){out.rotations[i]=R;out.positions[i]=Eigen::Vector3d(number(transl,t*3),number(transl,t*3+1),number(transl,t*3+2))*scale+out.rest_positions[j];}else{for(int a=0;a<3;++a)for(int b=0;b<3;++b){double sum=0.;for(int k=0;k<3;++k)sum=std::fma(out.rotations[t*77+p](a,k),R(k,b),sum);out.rotations[i](a,b)=sum;}Eigen::Vector3d delta=out.rest_positions[j]-out.rest_positions[p];for(int a=0;a<3;++a){double sum=std::fma(out.rotations[t*77+p](a,2),delta[2],out.rotations[t*77+p](a,0)*delta[0])+out.rotations[t*77+p](a,1)*delta[1];out.positions[i][a]=out.positions[t*77+p][a]+sum;}}}
 if(up=="y"){Eigen::Matrix3d C;C<<1,0,0,0,0,-1,0,1,0;for(size_t i=0;i<out.positions.size();++i){out.positions[i]=C*out.positions[i];out.rotations[i]=C*out.rotations[i];}}
 out.meta.set("format",umr::Value::string("soma_npz"));out.meta.set("ground",umr::Value::string("data"));
 std::string source=path.filename().string(),source_root="unknown";for(auto&[label,base]:std::vector<std::pair<std::string,std::filesystem::path>>{{"data",data_root},{"repo",repository_root}}){if(base.empty())continue;auto rel=std::filesystem::weakly_canonical(path).lexically_relative(std::filesystem::weakly_canonical(base));if(!rel.empty()&&*rel.begin()!=".."){source=rel.generic_string();source_root=label;break;}}
 out.meta.set("source",umr::Value::string(source));out.meta.set("source_root",umr::Value::string(source_root));out.meta.set("identity_model_type",umr::Value::string(str(c,"identity_model_type","")));
 if(find(c,"source_file"))out.meta.set("converted_from",umr::Value::string(str(c,"source_file","")));
 if(find(c,"converter")){umr::Value tool=umr::Value::string("unknown");try{auto v=umr::parse_json(str(c,"converter",""));if(auto*p=v.find("tool"))tool=*p;}catch(const std::exception&){}out.meta.set("converter",tool);}
 out.validate();return out;
}
}
