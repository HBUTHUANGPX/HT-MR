#include "trajectory_filter.hpp"
#include <array>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
namespace {
uint32_t read_u32(std::istream& in){std::array<unsigned char,4>b{};in.read(reinterpret_cast<char*>(b.data()),4);if(!in)throw std::runtime_error("truncated fixture header");return uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);}
double read_f64(std::istream&in){std::array<unsigned char,8>b{};in.read(reinterpret_cast<char*>(b.data()),8);if(!in)throw std::runtime_error("truncated fixture values");uint64_t u=0;for(int i=7;i>=0;--i)u=(u<<8)|b[i];double d;std::memcpy(&d,&u,8);return d;}
}
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: test_trajectory_filter fixture.bin");std::ifstream in(argv[1],std::ios::binary);if(!in)throw std::runtime_error("fixture missing");char magic[8];in.read(magic,8);if(!in||std::string(magic,8)!="HTSGF001")throw std::runtime_error("fixture magic");auto count=read_u32(in);size_t values=0;
 const std::array<htmr::emr::dexterous::SavgolMode,5> modes{htmr::emr::dexterous::SavgolMode::Interp,htmr::emr::dexterous::SavgolMode::Mirror,htmr::emr::dexterous::SavgolMode::Nearest,htmr::emr::dexterous::SavgolMode::Constant,htmr::emr::dexterous::SavgolMode::Wrap};
 for(uint32_t ci=0;ci<count;++ci){auto T=read_u32(in),C=read_u32(in),w=read_u32(in),o=read_u32(in),m=read_u32(in),has=read_u32(in);if(m>=modes.size())throw std::runtime_error("fixture mode");Eigen::MatrixXd q(T,C);for(Eigen::Index r=0;r<T;++r)for(Eigen::Index c=0;c<C;++c)q(r,c)=read_f64(in);htmr::emr::dexterous::MovingFrame frame;const auto*fp=static_cast<const htmr::emr::dexterous::MovingFrame*>(nullptr);if(has){frame.rotation.resize(T,9);frame.translation.resize(T,3);for(Eigen::Index i=0;i<frame.rotation.size();++i)frame.rotation.data()[i]=read_f64(in);for(Eigen::Index i=0;i<frame.translation.size();++i)frame.translation.data()[i]=read_f64(in);fp=&frame;}Eigen::MatrixXd expected(T,C);for(Eigen::Index r=0;r<T;++r)for(Eigen::Index c=0;c<C;++c)expected(r,c)=read_f64(in);auto actual=htmr::emr::dexterous::savgol_trajectory(q,w,o,modes[m],fp);if(actual.rows()!=expected.rows()||actual.cols()!=expected.cols())throw std::runtime_error("output shape");for(Eigen::Index i=0;i<actual.size();++i){++values;if(std::memcmp(&actual.data()[i],&expected.data()[i],8)){throw std::runtime_error("case "+std::to_string(ci)+" differing scalar "+std::to_string(i)+" actual="+std::to_string(actual.data()[i])+" expected="+std::to_string(expected.data()[i]));}}}
 if(in.peek()!=EOF)throw std::runtime_error("fixture trailing bytes");std::cout<<count<<" original-oracle trajectory cases; "<<values<<" exact float64 outputs\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
