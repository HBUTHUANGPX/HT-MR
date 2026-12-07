#include "hand_float_fk.hpp"
#include <ATen/Parallel.h>
#include <fstream>
#include <iostream>
#include <cstring>
#include <filesystem>
#include <array>
int main(int argc,char**argv){try{
 if(argc!=4 && argc!=5)throw std::runtime_error("geometry URDF fixture-directory required");
 if(at::get_num_threads()!=16)throw std::runtime_error("16 ATen threads required");
 std::ifstream g(argv[1]);auto model=htmr::emr::DexterousHandModel::load(g,argv[2]);
 size_t count=0,mismatch=0;
 for(int batch:argc==5?std::vector<int>{1024,3945}:std::vector<int>{1,2,3,5,16,33,257})for(int mirror:{0,1}){
  auto path=std::filesystem::path(argv[3])/("b"+std::to_string(batch)+"-m"+std::to_string(mirror)+".bin");
  std::ifstream f(path,std::ios::binary);std::array<int64_t,4> shape{};f.read(reinterpret_cast<char*>(shape.data()),sizeof(shape));
  if(!f||shape[0]!=batch||shape[1]!=model.robot().nv()||shape[2]!=static_cast<int64_t>(model.geometry().capsules.size())||shape[3]!=mirror)throw std::runtime_error("fixture header");
  Eigen::MatrixXd q(shape[0],shape[1]);for(int i=0;i<q.rows();++i)for(int j=0;j<q.cols();++j)f.read(reinterpret_cast<char*>(&q(i,j)),8);
  auto actual=htmr::emr::hand_float_capsules(model,q,mirror);
  size_t diff=0;
  for(const auto& frame:actual)for(const auto& c:frame){double values[]={c.p0[0],c.p0[1],c.p0[2],c.p1[0],c.p1[1],c.p1[2],c.radius};for(double v:values){double e;f.read(reinterpret_cast<char*>(&e),8);if(!f)throw std::runtime_error("truncated fixture");++count;if(std::memcmp(&v,&e,8)){++diff;if(diff==1)std::cerr<<path<<" first "<<std::hexfloat<<v<<" expected "<<e<<std::defaultfloat<<'\n';}}}
  if(f.peek()!=EOF)throw std::runtime_error("trailing fixture");mismatch+=diff;
  std::cout<<path.filename()<<" mismatch="<<diff<<'\n';
 }
 if(at::get_num_threads()!=16)throw std::runtime_error("changed global threads");
 std::cout<<count<<" values "<<mismatch<<" mismatch; ATen=16\n";return mismatch?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
