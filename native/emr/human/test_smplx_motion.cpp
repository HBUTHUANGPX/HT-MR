#include <vector>
#include "smplx.hpp"
#include "motion.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <fstream>
#include <cstring>
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=3 && argc!=4)return 2;
 const bool extended=argc==4;
 if(extended && at::get_num_threads()!=16)throw std::runtime_error("extended gate requires 16 ATen threads");
 const std::filesystem::path fixtures=argv[1],models=argv[2];size_t compared=0,different=0;
 for(const std::string name:{"full55","flat55","smplh52","split","split_no_hand","template-expression","empty-betas"}){
  bool extra=name=="template-expression"||name=="empty-betas";
  auto input=fixtures/((extra?std::string("full55"):name)+".npz");
  auto params=htmr::emr::read_smplx_npz(input);
  if(name=="empty-betas")params.betas.resize(0);
  if(name=="template-expression"){
   auto arrays=umr::load_cache(models/"smplx/SMPLX_NEUTRAL.npz");
   for(const auto&[key,a]:arrays)if(key=="v_template"){
    auto vertices=umr::array_tensor(a).to(at::kDouble).contiguous();double delta[3]={.001,-.002,.003};
    for(int64_t i=0;i<vertices.numel();++i)vertices.data_ptr<double>()[i]+=delta[i%3];
    params.template_vertices=umr::tensor_array(vertices);
   }
   auto expression=at::empty({5,12},at::TensorOptions().dtype(at::kDouble));
   for(int t=0;t<5;++t)for(int k=0;k<12;++k)expression.data_ptr<double>()[t*12+k]=.0123*(t+1)*(k-3);
   params.expression=umr::tensor_array(expression);
  }
  auto motion=extra?htmr::emr::smplx_motion(params,models):htmr::emr::load_motion_npz(input,models);
  for(int batch:extended?std::vector<int>{1,3,5,16}:std::vector<int>{2048,2}){
   auto m=batch==2048?motion:htmr::emr::smplx_motion(params,models,batch);
   std::ifstream f(fixtures/(name+"-fk.bin"),std::ios::binary);
   auto check=[&](double value){double expected;f.read(reinterpret_cast<char*>(&expected),8);if(!f)throw std::runtime_error("missing/truncated reference");++compared;different+=std::memcmp(&value,&expected,8)!=0;};
   for(const auto&v:m.rest_positions)for(double x:v)check(x);check(m.rest_ground);
   for(size_t i=0;i<m.positions.size();++i){for(double x:m.positions[i])check(x);for(int a=0;a<3;++a)for(int b=0;b<3;++b)check(m.rotations[i](a,b));}
   if(f.peek()!=EOF||m.num_frames()!=5||m.joint_names.size()!=55)throw std::runtime_error("output dimensions");
  }
 }
 std::cout<<compared<<" values, "<<different<<" unequal values\n";return different?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
