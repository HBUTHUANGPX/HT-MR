#include "floating_overlap.hpp"
#include "emr/dexterous/geometry_backend.hpp"
#include <mujoco/mujoco.h>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
Pose multiply(const Pose&a,const Pose&b){Pose c;for(int i=0;i<4;++i)for(int j=0;j<4;++j){double v=0;for(int k=0;k<4;++k)v=std::fma(a(i,k),b(k,j),v);c(i,j)=v;}return c;}
int distance(const mjModel&m,int a,int b){std::vector<int>aa,bb;for(;;){aa.push_back(a);if(!a)break;a=m.body_parentid[a];}for(;;){bb.push_back(b);if(!b)break;b=m.body_parentid[b];}for(size_t i=0;i<aa.size();++i){auto j=std::find(bb.begin(),bb.end(),aa[i]);if(j!=bb.end())return i+(j-bb.begin());}throw std::runtime_error("MuJoCo disconnected body tree");}
}
Vector floating_hand_overlap(const NativeHeadEvaluator&evaluator,const CombinedHoiRobot&combined,
 const BodyStageBindings&binding,std::span<const std::string>names,const std::array<Matrix,2>&q,double distmax){
 const auto&m=evaluator.model();const int T=q[0].rows();for(const auto&x:q)if(x.rows()!=T||x.cols()!=static_cast<int>(names.size()+6)||!x.allFinite())throw std::invalid_argument("HOI overlap floating dimensions");
 std::unique_ptr<mjData,decltype(&mj_deleteData)>data(mj_makeData(&m),mj_deleteData);if(!data)throw std::runtime_error("HOI overlap allocation");
 std::array<std::set<int>,2>bodies;std::array<std::vector<int>,2>geoms,qpos;std::array<int,2>palms;
 std::set<int>eval(evaluator.collision_geoms().begin(),evaluator.collision_geoms().end());eval.insert(evaluator.supplement_geoms().begin(),evaluator.supplement_geoms().end());
 for(int side=0;side<2;++side){for(const auto&name:binding.hand_links[side]){int id=mj_name2id(&m,mjOBJ_BODY,name.c_str());if(id>=0)bodies[side].insert(id);}palms[side]=mj_name2id(&m,mjOBJ_BODY,combined.palm_links[side].c_str());if(palms[side]<0)throw std::invalid_argument("HOI evaluator lacks composed palm body");
  for(int g:eval)if(bodies[side].contains(m.geom_bodyid[g])&&m.geom_type[g]!=mjGEOM_PLANE)geoms[side].push_back(g);
  if(geoms[side].empty())throw std::invalid_argument("HOI evaluator lacks hand collision geoms");
  for(const auto&name:names){auto it=std::find(combined.hand_joints[0].begin(),combined.hand_joints[0].end(),name);if(it==combined.hand_joints[0].end())throw std::invalid_argument("HOI overlap unknown hand joint");const auto&full=combined.hand_joints[side].at(it-combined.hand_joints[0].begin());int j=mj_name2id(&m,mjOBJ_JOINT,full.c_str());if(j<0||m.jnt_type[j]==mjJNT_FREE||m.jnt_type[j]==mjJNT_BALL)throw std::invalid_argument("HOI evaluator hand joint invalid");qpos[side].push_back(m.jnt_qposadr[j]);}
 }
 auto reset=[&](double height){mju_zero(data->qpos,m.nq);for(int j=0;j<m.njnt;++j){int a=m.jnt_qposadr[j];if(m.jnt_type[j]==mjJNT_FREE){data->qpos[a+2]=height;data->qpos[a+3]=1;}else if(m.jnt_type[j]==mjJNT_BALL)data->qpos[a]=1;}};
 reset(2);mj_forward(&m,data.get());mj_collision(&m,data.get());std::set<std::pair<int,int>>excluded;
 for(int i=0;i<data->ncon;++i){const auto&c=data->contact[i];if(c.geom1<0||c.geom2<0||!eval.contains(c.geom1)||!eval.contains(c.geom2))continue;auto pair=std::minmax(m.geom_bodyid[c.geom1],m.geom_bodyid[c.geom2]);excluded.emplace(pair.first,pair.second);}
 int tree=2;if(auto ev=combined.humanoid.find("evaluation"))if(auto td=ev->find("self_collision_tree_distance"))tree=std::stoi(td->text);
 std::vector<std::pair<int,int>>pairs;for(int a:geoms[0])for(int b:geoms[1]){auto bodypair=std::minmax(m.geom_bodyid[a],m.geom_bodyid[b]);if(!((m.geom_contype[a]&m.geom_conaffinity[b])||(m.geom_contype[b]&m.geom_conaffinity[a]))||excluded.contains(bodypair)||distance(m,bodypair.first,bodypair.second)<=tree)continue;pairs.emplace_back(a,b);}
 Vector out=Vector::Zero(T);Pose reflect=Pose::Identity(),local=Pose::Identity();reflect(0,0)=-1;local.topLeftCorner<3,3>()=combined.hand_mirror;
 for(int t=0;t<T;++t){reset(0);for(int side=0;side<2;++side)for(size_t j=0;j<names.size();++j)data->qpos[qpos[side][j]]=q[side](t,6+j);mj_forward(&m,data.get());
  for(int side=0;side<2;++side){Pose palm=Pose::Identity(),target=Pose::Identity();for(int i=0;i<3;++i){palm(i,3)=data->xpos[3*palms[side]+i];for(int j=0;j<3;++j)palm(i,j)=data->xmat[9*palms[side]+3*i+j];}target.topLeftCorner<3,3>()=rotation_vector_matrix(q[side].block<1,3>(t,3).transpose());target.topRightCorner<3,1>()=q[side].block<1,3>(t,0).transpose();if(side)target=multiply(multiply(reflect,target),local);const Pose shift=multiply(target,geometry_backend::inverse4(palm));
   for(int g:geoms[side]){Pose before=Pose::Identity();for(int i=0;i<3;++i){before(i,3)=data->geom_xpos[3*g+i];for(int j=0;j<3;++j)before(i,j)=data->geom_xmat[9*g+3*i+j];}const Vec3 translated=geometry_backend::rotate(Eigen::Matrix<double,4,4,Eigen::RowMajor>(shift),before.topRightCorner<3,1>(),false);Pose after=Pose::Identity();for(int i=0;i<3;++i){for(int j=0;j<3;++j){double v=0;for(int k=0;k<3;++k)v=std::fma(shift(i,k),before(k,j),v);after(i,j)=v;}after(i,3)=translated[i]+shift(i,3);}for(int i=0;i<3;++i){data->geom_xpos[3*g+i]=after(i,3);for(int j=0;j<3;++j)data->geom_xmat[9*g+3*i+j]=after(i,j);}}
  }
  for(auto[a,b]:pairs){double d=0;for(int k=0;k<3;++k){double v=data->geom_xpos[3*a+k]-data->geom_xpos[3*b+k];d+=v*v;}if(std::sqrt(d)>m.geom_rbound[a]+m.geom_rbound[b])continue;const double separation=mj_geomDistance(&m,data.get(),a,b,distmax,nullptr);if(separation<0)out[t]=std::max(out[t],-separation);}
 }
 return out;
}
}
