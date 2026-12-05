#include "surface_pair_distance.hpp"
#include "surface_numeric_evidence.hpp"
#include <fstream>
using namespace htmr::emr;
int main(int argc,char**argv){try {
 if(argc!=2)throw std::runtime_error("usage: pair-distance reference");
 std::ifstream f(argv[1],std::ios::binary);
 auto read=[&]<class T>(){T v;f.read(reinterpret_cast<char*>(&v),sizeof v);if(!f)throw std::runtime_error("truncated pair-distance fixture");return v;};
 char magic[8];f.read(magic,8);if(std::string(magic,8)!="HTPD0001")throw std::runtime_error("pair-distance magic");
 auto batches=read.operator()<uint32_t>();surface_test::NumericEvidence evidence;
 for(uint32_t b=0;b<batches;++b){auto n=read.operator()<uint32_t>();for(uint32_t i=0;i<n;++i){Eigen::Vector3d a,c;for(auto* v:{&a,&c})for(int j=0;j<3;++j)(*v)[j]=read.operator()<double>();double expected=read.operator()<double>();evidence.add("pair-distance",surface_detail::surface_pair_distance(a-c,i,n),expected);}}
 evidence.print();return evidence.mismatches()?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
