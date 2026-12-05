#include "sphere_floor.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <stdexcept>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated point-floor fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=3)return 2;std::filesystem::path root=argv[1];std::ifstream names(root/"joint_order.txt");std::vector<std::string> order;std::string name;while(std::getline(names,name))if(!name.empty())order.push_back(name);
 auto robot=htmr::emr::RobotKinematics::from_urdf((root/"g1_29dof_rev_1_0.urdf").string(),order);
 std::ifstream f(argv[2],std::ios::binary);auto count=read<uint32_t>(f),nq=read<uint32_t>(f),nv=read<uint32_t>(f);if(nq!=robot.nq()||nv!=robot.nv())throw std::runtime_error("point-floor fixture shape");
 Eigen::VectorXd q(nq);for(auto&v:q)v=read<double>(f);double gain=read<double>(f),penalty=read<double>(f),margin=read<double>(f);
 std::vector<htmr::emr::FloorSphere> points;
 for(unsigned i=0;i<count;++i){auto len=read<uint32_t>(f);std::string joint(len,'\0');f.read(joint.data(),len);std::string link;
  for(const auto&j:robot.joints())if(j.name==joint)link=j.child;
  if(link.empty())throw std::runtime_error("unknown fixture joint "+joint);
  Eigen::Vector3d point;for(auto&v:point)v=read<double>(f);points.push_back({link,point,0.});
 }
 auto rows=htmr::emr::sphere_floor(robot,robot.forward(q),points,-1,gain,penalty,margin);size_t count_values=0,different=0;double max_abs=0.;
 auto check=[&](double v){auto expected=read<double>(f);++count_values;if(std::memcmp(&v,&expected,8)){++different;max_abs=std::max(max_abs,std::abs(v-expected));}};
 for(unsigned i=0;i<count;++i)for(unsigned j=0;j<nv;++j)check(rows.G(i,j));for(auto v:rows.h)check(v);
 if(f.peek()!=EOF)throw std::runtime_error("extra point-floor fixture data");std::cout<<count_values<<" values, "<<different<<" different, max_abs="<<max_abs<<'\n';return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
