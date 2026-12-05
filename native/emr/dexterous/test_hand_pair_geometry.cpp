#include "hand_pair_geometry.hpp"
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("reference required");std::ifstream f(argv[1]);std::string tag;int cases;f>>tag>>cases;
 if(tag!="HTPAIR01")throw std::runtime_error("reference magic");size_t count=0;
 auto check=[&](double actual){double expected;f>>expected;if(!f||std::bit_cast<uint64_t>(actual)!=std::bit_cast<uint64_t>(expected))throw std::runtime_error("bimanual reference mismatch scalar "+std::to_string(count));++count;};
 for(int k=0;k<cases;++k){int T,C,D;f>>T>>C>>D;HandCapsuleTrajectory a(T,std::vector<DexterousOtherCapsule>(C)),b(T,std::vector<DexterousOtherCapsule>(D));
  for(auto* x:{&a,&b}){for(auto& fr:*x)for(auto& c:fr)for(auto* p:{&c.p0,&c.p1})for(int j=0;j<3;++j)f>>(*p)[j];for(auto& fr:*x)for(auto& c:fr)f>>c.radius;}
  for(int t=0;t<T;++t)for(const auto& x:a[t])for(const auto& y:b[t])check(hand_segment_distance(x.p0,x.p1,y.p0,y.p1));
  auto gap=hand_capsule_gap_mm(a,b);for(double x:gap)check(x);
  auto other=hand_other_constraints(a,b,2);for(const auto& fr:other)for(const auto& c:fr)check(c.radius);
 }
 Eigen::VectorXd gap(8);gap<<10,10,10,2.5,10,10,1,10;
 if(hand_pair_window(gap,2,1,2)!=std::vector<bool>({false,true,true,true,true,true,true,false}))throw std::runtime_error("window must pad earlier only");
 bool rejected=false;try{hand_capsule_gap_mm({},{});}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("empty trajectories accepted");
 std::cout<<count<<" exact capsule geometry scalars; causal window passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
