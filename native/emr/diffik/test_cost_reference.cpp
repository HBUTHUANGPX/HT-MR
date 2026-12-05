#include "assembly.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <stdexcept>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated cost fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);auto rows=read<uint32_t>(f),constraints=read<uint32_t>(f);
 htmr::emr::TaskRows t{Eigen::MatrixXd::Zero(rows,1),Eigen::VectorXd(rows),Eigen::VectorXd(rows)};Eigen::VectorXd h(constraints),penalty(constraints);
 for(auto*vector:{&t.desired,&t.weight,&h,&penalty})for(auto&v:*vector)v=read<double>(f);
 double expected_error=read<double>(f),expected_cost=read<double>(f);if(f.peek()!=EOF)throw std::runtime_error("extra cost fixture data");
 auto result=htmr::emr::assemble(t,Eigen::VectorXd::Zero(1),1.,Eigen::MatrixXd::Zero(constraints,1),h,penalty,Eigen::MatrixXd(0,1),Eigen::VectorXd(0));
 auto error=result.qp.P(0,0);bool bad=std::memcmp(&error,&expected_error,8)||std::memcmp(&result.cost,&expected_cost,8);
 std::cout<<std::hexfloat<<"task_error="<<error<<" expected="<<expected_error<<" cost="<<result.cost<<" expected="<<expected_cost<<'\n';return bad?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
