#include "assembly.hpp"
#include <fstream>
#include <iostream>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>
template<class T>T read(std::istream&f){T v;f.read(reinterpret_cast<char*>(&v),sizeof(v));if(!f)throw std::runtime_error("truncated Gram fixture");return v;}
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream f(argv[1],std::ios::binary);auto cases=read<uint32_t>(f);size_t compared=0,different=0;
 struct Fixture { htmr::emr::TaskRows rows; Eigen::MatrixXd expected; };
 std::vector<Fixture> fixtures;
 for(uint32_t c=0;c<cases;++c){auto rows=read<uint32_t>(f),n=read<uint32_t>(f);htmr::emr::TaskRows t{Eigen::MatrixXd(rows,n),Eigen::VectorXd::Zero(rows),Eigen::VectorXd::Ones(rows)};
  for(unsigned i=0;i<rows;++i)for(unsigned j=0;j<n;++j)t.J(i,j)=read<double>(f);
  Eigen::MatrixXd expected(n,n);
  for(unsigned i=0;i<n;++i)for(unsigned j=0;j<n;++j)expected(i,j)=read<double>(f);
  fixtures.push_back({std::move(t),std::move(expected)});
 }
 if(f.peek()!=EOF)throw std::runtime_error("extra fixture data");
 auto compare=[&](const Eigen::MatrixXd& value,const Eigen::MatrixXd& expected,uint32_t c,int pass){
  if(value.rows()!=expected.rows()||value.cols()!=expected.cols())throw std::runtime_error("Gram shape mismatch");
  for(Eigen::Index i=0;i<value.rows();++i)for(Eigen::Index j=0;j<value.cols();++j){
   ++compared;if(std::memcmp(&value(i,j),&expected(i,j),sizeof(double))){
    if(!different)std::cerr<<"first mismatch case="<<c<<" pass="<<pass<<" row="<<i<<" col="<<j<<'\n';++different;
   }
  }
 };
 // Revisit frozen values after growing and shrinking scratch. Non-unit,
 // power-of-two weights preserve the exact weighted input from the fixture.
 std::vector<htmr::emr::Linearization> retained;
 for(int pass=0;pass<3;++pass)for(uint32_t k=0;k<cases;++k){
  const auto c=pass==1?cases-1-k:k;
  auto t=fixtures[c].rows;const auto n=t.J.cols();
  if(pass)for(Eigen::Index i=0;i<t.J.rows();++i){
   t.weight[i]=i%2?2.:0.5;
   for(Eigen::Index j=0;j<n;++j)t.J(i,j)/=t.weight[i];
  }
  auto a=htmr::emr::assemble(t,Eigen::VectorXd::Zero(n),0.,Eigen::MatrixXd(0,n),Eigen::VectorXd(0),Eigen::VectorXd(0),Eigen::MatrixXd(0,n),Eigen::VectorXd(0));
  compare(a.qp.P,fixtures[c].expected,c,pass);
  if(pass==0)retained.push_back(std::move(a));
 }
 // Returned QPs must own their storage across subsequent assembly calls.
 for(uint32_t c=0;c<cases;++c)compare(retained[c].qp.P,fixtures[c].expected,c,3);
 std::cout<<cases<<" cases, "<<compared<<" values, "<<different<<" different\n";return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
