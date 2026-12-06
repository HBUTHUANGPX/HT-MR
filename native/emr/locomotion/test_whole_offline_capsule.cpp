#include "capsules.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <stdexcept>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated capsule fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=3)return 2;std::filesystem::path root=argv[1];std::ifstream names(root/"joint_order.txt");std::vector<std::string> order;std::string name;while(std::getline(names,name))if(!name.empty())order.push_back(name);
 auto robot=htmr::emr::RobotKinematics::from_urdf((root/"g1_29dof_rev_1_0.urdf").string(),order);
 std::ifstream f(argv[2],std::ios::binary);auto count=read<uint32_t>(f),np=read<uint32_t>(f),nr=read<uint32_t>(f),nq=read<uint32_t>(f),nv=read<uint32_t>(f);if(nq!=robot.nq()||nv!=robot.nv())throw std::runtime_error("capsule fixture shape");
 Eigen::VectorXd q(nq);for(auto&v:q)v=read<double>(f);double gain=read<double>(f),penalty=read<double>(f);
 std::vector<htmr::emr::Capsule> capsules;
 for(unsigned i=0;i<count;++i){auto len=read<uint32_t>(f);std::string joint(len,'\0');f.read(joint.data(),len);std::string link;
  for(const auto&j:robot.joints())if(j.name==joint)link=j.child;
  if(joint=="yaw_joint")link=robot.root_link(); // Frax floating-base root alias.
  if(link.empty())throw std::runtime_error("unknown fixture joint "+joint);
  Eigen::Vector3d p0,p1;for(auto&v:p0)v=read<double>(f);for(auto&v:p1)v=read<double>(f);capsules.push_back({link,p0,p1,read<double>(f)});
 }
 std::vector<htmr::emr::CapsulePair> pairs;for(unsigned i=0;i<np;++i){int a=read<uint32_t>(f),b=read<uint32_t>(f);pairs.push_back({a,b,read<double>(f)});}
 size_t values=0,different=0,poses=0;double max_abs=0.;
 auto check_pose=[&](){
 auto result=htmr::emr::capsule_rows(robot,robot.forward(q),capsules,pairs,nr,gain,penalty,htmr::emr::CapsuleNormalContext::WholeOfflineSelected32);++poses;
 for(size_t n : {size_t(1),size_t(3),size_t(4),size_t(7),size_t(15),size_t(16),pairs.size()}){
  auto subset=pairs;subset.resize(n);auto pose=robot.forward(q);
  auto reference=htmr::emr::capsule_rows(robot,pose,capsules,subset,-1,1.,1.);
  for(bool whole : {false,true}){auto fast=htmr::emr::capsule_clearances(robot,pose,capsules,subset,whole);const auto&expected=whole?reference.rows.h:reference.clearance;
   if(std::memcmp(fast.data(),expected.data(),n*sizeof(double)))throw std::runtime_error("clearance fast path changed bits");}
 }
 auto check=[&](double v){auto expected=read<double>(f);++values;if(std::memcmp(&v,&expected,8)){++different;if(different<20)std::cerr<<"index="<<values-1<<" got="<<std::hexfloat<<v<<" expected="<<expected<<'\n';max_abs=std::max(max_abs,std::abs(v-expected));}};
 for(auto v:result.clearance)check(v);for(auto v:result.selected)if(v!=read<int32_t>(f))throw std::runtime_error("capsule selection differs");
 for(unsigned i=0;i<nr;++i)for(unsigned j=0;j<nv;++j)check(result.rows.G(i,j));for(auto v:result.rows.h)check(v);
 };check_pose();
 // Explicitly reject unproved selected counts and the no-top_k context.
 for(int limit : {-1,0,1,31,33,static_cast<int>(pairs.size())}) {
  bool rejected=false;
  try { htmr::emr::capsule_rows(robot,robot.forward(q),capsules,pairs,limit,gain,penalty,htmr::emr::CapsuleNormalContext::WholeOfflineSelected32); }
  catch(const std::invalid_argument&) { rejected=true; }
  if(!rejected)throw std::runtime_error("unproved capsule context accepted");
 }
 auto small=pairs;small.resize(32);bool rejected=false;
 try { htmr::emr::capsule_rows(robot,robot.forward(q),capsules,small,32,gain,penalty,htmr::emr::CapsuleNormalContext::WholeOfflineSelected32); }
 catch(const std::invalid_argument&) { rejected=true; }
 if(!rejected)throw std::runtime_error("unselected 32-pair context accepted");
 // Optional sequence trailer: uint32 additional poses, each q followed by the
 // unchanged clearance / selected / G / h record. The original fixture stays valid.
 if(f.peek()!=EOF){auto additional=read<uint32_t>(f);for(uint32_t i=0;i<additional;++i){for(auto&v:q)v=read<double>(f);check_pose();}}
 if(f.peek()!=EOF)throw std::runtime_error("extra capsule fixture data");std::cout<<poses<<" poses, "<<values<<" values, "<<different<<" different, max_abs="<<max_abs<<'\n';return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
