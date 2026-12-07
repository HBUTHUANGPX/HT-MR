#include <vector>
#include "smplx.hpp"
#include "motion.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <fstream>
#include <cstring>
#include <iostream>
#include <chrono>
namespace {
void same_motion(const htmr::emr::HumanMotion&a,const htmr::emr::HumanMotion&b){
 auto same=[](double x,double y){if(std::memcmp(&x,&y,sizeof(double)))throw std::runtime_error("cached SMPL-X motion differs by bits");};
 if(a.parents!=b.parents||a.joint_names!=b.joint_names||a.positions.size()!=b.positions.size()||a.rotations.size()!=b.rotations.size()||a.rest_positions.size()!=b.rest_positions.size())throw std::runtime_error("cached SMPL-X dimensions differ");
 same(a.rest_ground,b.rest_ground);
 for(size_t j=0;j<a.rest_positions.size();++j)for(int k=0;k<3;++k)same(a.rest_positions[j][k],b.rest_positions[j][k]);
 for(size_t j=0;j<a.positions.size();++j){for(int k=0;k<3;++k)same(a.positions[j][k],b.positions[j][k]);for(int r=0;r<3;++r)for(int c=0;c<3;++c)same(a.rotations[j](r,c),b.rotations[j](r,c));}
}
void cache_regression(){
 struct TemporaryModels{
  std::filesystem::path root=std::filesystem::temp_directory_path()/("htmr-smplx-cache-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  ~TemporaryModels(){std::error_code ec;std::filesystem::remove_all(root,ec);}
 } temporary;
 const auto options=at::TensorOptions().dtype(at::kDouble);
 // Independent, exactly representable rest positions: identity joint regression,
 // beta[k]=1/2 and direction[k]=(k+1)/4096, rounded through float32.
 for(int model=0;model<2;++model){
  const auto root=temporary.root/std::to_string(model);
  std::filesystem::create_directories(root/"smplx");
  auto dirs=at::empty({55,3,400},options);
  for(int64_t i=0;i<dirs.numel();++i)dirs.data_ptr<double>()[i]=double(i%400+1)/4096.+0x1p-40;
  auto parents=at::zeros({2,55},options);
  umr::save_cache(root/"smplx/SMPLX_NEUTRAL.npz",{
   {"shapedirs",umr::tensor_array(dirs)},
   {"v_template",umr::tensor_array(at::full({55,3},model+1.,options))},
   {"J_regressor",umr::tensor_array(at::eye(55,options))},
   {"kintree_table",umr::tensor_array(parents)},
   {"hands_meanl",umr::tensor_array(at::full({45},.03125,options))},
   {"hands_meanr",umr::tensor_array(at::full({45},-.0625,options))}});
 }
 const std::vector<int> lengths{0,1,10,16,300};
 std::vector<htmr::emr::SmplxParams> inputs;
 std::vector<htmr::emr::HumanMotion> expected;
 for(int model=0;model<2;++model)for(int n:lengths){
  htmr::emr::SmplxParams p;p.poses=decltype(p.poses)::Zero(2,165);p.translation=decltype(p.translation)::Zero(2,3);p.betas=Eigen::VectorXd::Constant(n,.5);p.flat_hand_mean=true;
  auto motion=htmr::emr::smplx_motion(p,temporary.root/std::to_string(model),1);
  const double rest=model+1.+double(n*(n+1))/16384.;
  for(const auto&position:motion.rest_positions)for(double value:position)if(std::memcmp(&value,&rest,sizeof(double)))throw std::runtime_error("SMPL-X beta slice or float32 rounding changed");
  inputs.push_back(p);expected.push_back(motion);
 }
 // Cache hits must not reopen the immutable model assets. A global singleton,
 // beta-sized cache, or dangling NPZ storage breaks this alternating replay.
 for(int model=0;model<2;++model)std::filesystem::remove(temporary.root/std::to_string(model)/"smplx/SMPLX_NEUTRAL.npz");
 for(size_t k=lengths.size();k-->0;)for(int model=1;model>=0;--model){
  const size_t i=model*lengths.size()+k;
  same_motion(expected[i],htmr::emr::smplx_motion(inputs[i],temporary.root/std::to_string(model),1));
 }
 std::cout<<"SMPL-X repeated model paths and beta lengths: bitwise equal\n";
}
}
int main(int argc,char**argv){try{
 if(argc==2&&std::string(argv[1])=="--cache-only"){cache_regression();return 0;}
 if(argc!=3 && argc!=4)return 2;
 cache_regression();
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
