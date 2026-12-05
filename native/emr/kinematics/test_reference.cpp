#include "robot.hpp"
#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
namespace {
std::vector<std::string> lines(const std::filesystem::path& path) {std::ifstream f(path);if(!f)throw std::runtime_error("missing fixture "+path.string());std::vector<std::string> x;std::string s;while(std::getline(f,s))if(!s.empty())x.push_back(s);return x;}
template<class T>T read(std::istream& f){T x;f.read(reinterpret_cast<char*>(&x),sizeof x);if(!f)throw std::runtime_error("truncated fixture");return x;}
}
int main(int argc,char**argv){try{
 if(argc!=2&&argc!=3)throw std::runtime_error("expected fixture directory and optional reference file");if(std::endian::native!=std::endian::little)throw std::runtime_error("fixture is little endian");
 std::filesystem::path root(argv[1]);auto names=lines(root/"joint_order.txt"),links=lines(root/"links.txt");auto robot=htmr::emr::RobotKinematics::from_urdf((root/"g1_29dof_rev_1_0.urdf").string(),names);
 std::ifstream f(argc==3?std::filesystem::path(argv[2]):root/"g1_frax_100.bin",std::ios::binary);auto count=read<std::uint32_t>(f),nq=read<std::uint32_t>(f),nv=read<std::uint32_t>(f),nl=read<std::uint32_t>(f);if(nq!=robot.nq()||nv!=robot.nv()||nl!=links.size())throw std::runtime_error("fixture shape mismatch");
 size_t compared=0,mismatches=0;double max_error=0;
 for(unsigned c=0;c<count;++c){Eigen::VectorXd q(nq);for(auto& x:q)x=read<double>(f);auto p=robot.forward(q);
 for(const auto& link:links){auto t=robot.frame(p,link);auto j=robot.jacobian(p,link);auto check=[&](double actual){double expected=read<double>(f);++compared;if(std::memcmp(&actual,&expected,8)){if(!mismatches)std::cerr<<"first mismatch case="<<c<<" link="<<link<<" value="<<compared<<'\n';++mismatches;max_error=std::max(max_error,std::abs(actual-expected));}};for(int a=0;a<4;++a)for(int b=0;b<4;++b)check(t(a,b));for(int a=0;a<6;++a)for(int b=0;b<robot.nv();++b)check(j(a,b));}}
 if(f.peek()!=std::char_traits<char>::eof())throw std::runtime_error("trailing fixture data");std::cout<<"cases="<<count<<" compared="<<compared<<" byte_mismatches="<<mismatches<<" max_abs="<<max_error<<'\n';return mismatches?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
