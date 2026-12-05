#include "surface_information.hpp"
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <stdexcept>
#ifdef HTMR_TEST_INFORMATION_UMR_COEXIST
#include "umr/sparse_solve.hpp"
#include <array>
#include <cstring>
void check_umr_profile() {
  umr::SparseSystem a{3,{0,3,6,9},{0,1,2,0,1,2,0,1,2},
    {3.2,.7,-.2,.1,5.1,.6,-.4,.3,4.4}};
  auto x=umr::sparse_solve(a,{.8,-.3,.9},1);
  // Existing frozen SciPy 1.17.1 oracle from native/tests/dual_blas.cpp.
  const std::array<double,3> expected{0x1.21544b7eb3644p-2,
    -0x1.c7d2a39500b4bp-4,0x1.dc4a6378962cap-3};
  if(x.size()!=expected.size() || std::memcmp(x.data(),expected.data(),sizeof(expected)))
    throw std::runtime_error("UMR sparse profile changed beside EMR information smoother");
}
#endif
template<class T> T read(std::istream &in) {
  T v; in.read(reinterpret_cast<char*>(&v),sizeof(v));
  if(!in) throw std::runtime_error("truncated information fixture");
  return v;
}
Eigen::MatrixXd matrix(std::istream &in,int rows,int cols) {
  Eigen::MatrixXd out(rows,cols);
  for(int r=0;r<rows;++r)for(int c=0;c<cols;++c)out(r,c)=read<double>(in);
  return out;
}
int main(int argc,char**argv) { try {
  if(argc!=2||std::endian::native!=std::endian::little) return 2;
  std::ifstream in(argv[1],std::ios::binary);char magic[8];in.read(magic,8);
  if(!in||std::string(magic,8)!="HTINFO01")throw std::runtime_error("fixture magic");
#ifdef HTMR_TEST_INFORMATION_UMR_COEXIST
  // Exercise either load order in separate test processes.
  const bool emr_first=std::getenv("HTMR_TEST_EMR_FIRST")!=nullptr;
  if(!emr_first)check_umr_profile();
#endif
  auto cases=read<uint32_t>(in);size_t total=0,different=0;
  for(unsigned k=0;k<cases;++k){
    auto frames=read<uint32_t>(in),dofs=read<uint32_t>(in);double lambda=read<double>(in);
    auto delta=matrix(in,frames,dofs);std::vector<Eigen::MatrixXd> h;
    for(unsigned t=0;t<frames;++t)h.push_back(matrix(in,dofs,dofs));
    std::vector<bool> polished;for(unsigned t=0;t<frames;++t)polished.push_back(read<double>(in)!=0.);
    Eigen::VectorXd w=matrix(in,dofs,1);auto expected=matrix(in,frames,dofs);
    auto actual=htmr::emr::dexterous::information_smooth(delta,h,polished,w,lambda);
    if(actual.rows()!=frames||actual.cols()!=dofs||!actual.allFinite())throw std::runtime_error("output dimensions/finite");
    size_t count=0;for(Eigen::Index i=0;i<actual.size();++i){
      if(!std::isfinite(expected.data()[i]))throw std::runtime_error("nonfinite oracle");
      count+=std::bit_cast<uint64_t>(actual.data()[i])!=std::bit_cast<uint64_t>(expected.data()[i]);
    }
    different+=count;total+=actual.size();std::cout<<"case="<<k<<" differences="<<count<<'/'<<actual.size()<<'\n';
  }
#ifdef HTMR_TEST_INFORMATION_UMR_COEXIST
  check_umr_profile();
#endif
  if(!((cases==9&&total==474)||(cases==8&&total==435))||in.peek()!=EOF)throw std::runtime_error("fixture coverage");
  auto rejects=[](auto operation){bool rejected=false;try{operation();}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("invalid dimensions accepted");};
  const Eigen::MatrixXd delta=Eigen::MatrixXd::Ones(3,2);
  const Eigen::VectorXd weights=Eigen::VectorXd::Ones(2);
  const std::vector<bool> polished(3,true);
  rejects([&]{htmr::emr::dexterous::information_smooth(delta,{},polished,weights,1.);});
  rejects([&]{htmr::emr::dexterous::information_smooth(delta,std::vector<Eigen::MatrixXd>(3,Eigen::MatrixXd::Identity(1,1)),polished,weights,1.);});
  rejects([&]{htmr::emr::dexterous::information_smooth(delta,std::vector<Eigen::MatrixXd>(3,Eigen::MatrixXd::Constant(2,2,1e308)),polished,weights,1.);});
  rejects([&]{htmr::emr::dexterous::information_smooth(delta,std::vector<Eigen::MatrixXd>(3,Eigen::MatrixXd::Identity(2,2)),polished,weights,1e308);});
  bool singular=false;
  try{htmr::emr::dexterous::information_smooth(delta,std::vector<Eigen::MatrixXd>(3,-Eigen::MatrixXd::Identity(2,2)),polished,weights,.01);}
  catch(const std::runtime_error&){singular=true;}
  if(!singular)throw std::runtime_error("non-positive-definite system accepted");
  std::cout<<total<<" values, differences="<<different<<", invalid dimensions/SPD rejected\n";return different?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
