#include "surface_grid.hpp"
#include <bit>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: surface-seed-stream reference");
 std::ifstream f(argv[1],std::ios::binary);
 auto read=[&]<class T>(){T v;f.read(reinterpret_cast<char*>(&v),sizeof v);if(!f)throw std::runtime_error("truncated seed reference");return v;};
 char magic[8];f.read(magic,8);if(std::string(magic,8)!="HTSS0001")throw std::runtime_error("seed reference magic");
 auto count=read.operator()<uint32_t>();std::size_t nodes=0,differences=0;
 if(!count)throw std::runtime_error("empty seed reference");
 for(uint32_t i=0;i<count;++i){
  HandSurfaceGridOptions o;o.ray_retry_seed=read.operator()<uint32_t>();HandMesh m;
  m.vertices.resize(read.operator()<uint32_t>());for(auto&p:m.vertices)for(int j=0;j<3;++j)p[j]=read.operator()<double>();
  m.faces.resize(read.operator()<uint32_t>());for(auto&p:m.faces)for(int j=0;j<3;++j)p[j]=read.operator()<int32_t>();
  o.spacing=read.operator()<double>();o.margin=read.operator()<double>();o.surface_samples=read.operator()<uint32_t>();
  auto grid=build_hand_surface_grid(m,o);
  for(int j=0;j<3;++j)if(grid.origin[j]!=read.operator()<double>())throw std::runtime_error("seed grid origin");
  for(int j=0;j<3;++j)if(grid.shape[j]!=read.operator()<int32_t>())throw std::runtime_error("seed grid shape");
  std::size_t bad=0;for(float value:grid.values){auto expected=read.operator()<float>();++nodes;if(std::bit_cast<uint32_t>(value)!=std::bit_cast<uint32_t>(expected))++bad;}
  differences+=bad;std::cout<<"case="<<i<<" seed="<<*o.ray_retry_seed<<" bit_differences="<<bad<<'\n';
 }
 std::cout<<"cases="<<count<<" nodes="<<nodes<<" bit_differences="<<differences<<'\n';return differences?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
