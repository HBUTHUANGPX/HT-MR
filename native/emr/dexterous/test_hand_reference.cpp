#include "hand_replay_io.hpp"
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <filesystem>
using namespace htmr::emr;
namespace {
struct Difference {size_t count=0,bits=0;double max_abs=0;};
void compare(const Eigen::VectorXd& a,const Eigen::VectorXd& b,Difference& d){
 if(a.size()!=b.size()||!a.allFinite()||!b.allFinite())throw std::runtime_error("real hand reference dimensions/nonfinite output");
 for(int i=0;i<a.size();++i){++d.count;d.bits+=std::bit_cast<std::uint64_t>(a[i])!=std::bit_cast<std::uint64_t>(b[i]);d.max_abs=std::max(d.max_abs,std::abs(a[i]-b[i]));}
}
}
int main(int argc,char** argv){try{
 const bool flow=argc==3&&std::string(argv[2])=="--control-flow-only";
 if(argc!=2&&!flow)throw std::runtime_error("usage: hand-reference fixture-directory [--control-flow-only]");
 const std::filesystem::path root=argv[1];std::ifstream geom(root/"geometry.txt"),frames(root/"frames.txt"),ref(root/"reference.txt");
 if(!geom||!frames||!ref)throw std::runtime_error("real hand fixture open");
 const auto model=DexterousHandModel::load(geom,(root/"right_sharpa_wave.urdf").string());int n;auto options=hand_io::header(frames,n);
 int magic,nref;hand_io::read(ref,magic);hand_io::read(ref,nref);if(magic!=670045||nref!=n)throw std::runtime_error("reference header");
 auto carry=dexterous_init_hand_carry(model);Difference qdiff,sdiff,adiff,metrics;
 for(int i=0;i<n;++i){auto input=hand_io::frame(frames,model.geometry());auto got=dexterous_solve_hand_frame(model,input,carry,options);carry=got.carry;
  Eigen::VectorXd q(carry.q.size()),samples(3*carry.selected_local.size()),active(carry.active.size()),expected(6);hand_io::values(ref,q);hand_io::values(ref,samples);hand_io::values(ref,active);hand_io::values(ref,expected);
  Eigen::VectorXd local(samples.size());for(size_t j=0;j<carry.selected_local.size();++j)local.segment<3>(3*j)=carry.selected_local[j];
  compare(carry.q,q,qdiff);compare(local,samples,sdiff);compare(carry.active,active,adiff);
  auto& r=got.solve.result;Eigen::VectorXd actual(6);actual<<r.encoded_iterations(),r.evaluation.merit,r.evaluation.internal_cost,r.evaluation.total,r.evaluation.violation,got.solve.rescued?1.:0.;compare(actual,expected,metrics);
  if(actual[0]!=expected[0]||actual[5]!=expected[5]||(actual[4]<=0)!=(expected[4]<=0))throw std::runtime_error("raw trajectory control-flow differs at frame "+std::to_string(i));
  std::cout<<"frame="<<i<<" encoded_iters="<<actual[0]<<" pose_max_abs="<<(carry.q-q).cwiseAbs().maxCoeff()<<" merit_delta="<<actual[1]-expected[1]<<'\n';
 }
 for(const auto& [name,d]:{std::pair{"pose",qdiff},{"selected_local",sdiff},{"active",adiff},{"metrics",metrics}})std::cout<<name<<" mismatched_doubles="<<d.bits<<"/"<<d.count<<" max_abs="<<d.max_abs<<'\n';
 if(sdiff.bits||adiff.bits)throw std::runtime_error("raw trajectory selection/state differs");
 if(flow){std::cout<<"CONTROL FLOW ONLY: numerical/byte parity is NOT asserted by this mode\n";return 0;}
 return (qdiff.bits||metrics.bits)?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
