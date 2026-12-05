#include "robot.hpp"
#include <bit>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
namespace {
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated combined FK fixture");return v;}
std::string string(std::istream&f){auto n=read<uint32_t>(f);if(n>4096)throw std::runtime_error("invalid fixture string");std::string s(n,'\0');f.read(s.data(),n);if(!f)throw std::runtime_error("truncated string");return s;}
}
int main(int argc,char**argv){try{
 if(argc!=2&&argc!=3)throw std::runtime_error("usage: test_combined_fixed FIXTURE_DIR [--standalone-unfused]");
 const auto profile=argc==3?htmr::emr::FkArithmeticProfile::StandaloneUnfused:htmr::emr::FkArithmeticProfile::LegacyFused;
 if(argc==3&&std::string(argv[2])!="--standalone-unfused")throw std::runtime_error("unknown FK profile");
 std::filesystem::path dir(argv[1]);std::ifstream f(dir/"original-v1.bin",std::ios::binary);char magic[4];f.read(magic,4);const bool explicit_links=std::string(magic,4)=="CFK3";const bool root6d=std::string(magic,4)=="CFK2";if(!f||(!explicit_links&&!root6d&&std::string(magic,4)!="CFK1"))throw std::runtime_error("invalid combined FK fixture");
 size_t values=0,wrong=0;auto models=read<uint32_t>(f);
 for(uint32_t model=0;model<models;++model){auto file=string(f);auto n=read<uint32_t>(f);if(n>1000)throw std::runtime_error("invalid joint count");std::vector<std::string> order(n),links(n);for(uint32_t i=0;i<n;++i){order[i]=string(f);links[i]=string(f);}if(explicit_links){auto count=read<uint32_t>(f);if(count>1000)throw std::runtime_error("invalid link count");links.resize(count);for(auto&link:links)link=string(f);}if(root6d)links.insert(links.begin(),string(f));auto r=htmr::emr::RobotKinematics::from_urdf((dir/file).string(),order,profile);auto frames=read<uint32_t>(f);size_t local_wrong=0;
 for(uint32_t frame=0;frame<frames;++frame){Eigen::VectorXd q(r.nq());for(auto&x:q)x=read<double>(f);auto pose=r.forward(q);
 auto check=[&](double got){double expected=read<double>(f);++values;if(std::bit_cast<uint64_t>(got)!=std::bit_cast<uint64_t>(expected)){if(local_wrong<5)std::cerr<<file<<" frame="<<frame<<" value="<<values<<" native="<<std::hexfloat<<got<<" original="<<expected<<std::defaultfloat<<'\n';++wrong;++local_wrong;}};
 for(auto&link:links){auto tf=r.frame(pose,link);auto jac=r.jacobian(pose,link);for(int i=0;i<4;++i)for(int k=0;k<4;++k)check(tf(i,k));for(int i=0;i<6;++i)for(int k=0;k<r.nv();++k)check(jac(i,k));}
 // Every original fixed link remains addressable with finite FK/Jacobian.
 for(const auto&joint:r.joints())if(joint.type==htmr::emr::RobotJoint::Fixed){if(!r.frame(pose,joint.child).allFinite()||!r.jacobian(pose,joint.child).allFinite())throw std::runtime_error("invalid retained fixed link");}
 }
 std::cout<<file<<" frames="<<frames<<" bit_mismatches="<<local_wrong<<'\n';
 }
 if(f.peek()!=std::char_traits<char>::eof())throw std::runtime_error("trailing fixture data");std::cout<<"values="<<values<<" bit_mismatches="<<wrong<<'\n';return wrong?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
