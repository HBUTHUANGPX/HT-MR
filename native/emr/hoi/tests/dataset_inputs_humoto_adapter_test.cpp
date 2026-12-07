#include "dataset_inputs.hpp"
#include "umr/smplx.hpp"
#include <ATen/Parallel.h>
#include <nlohmann/json.hpp>
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("HUMOTO manifest and full/window mode required");
 nlohmann::json j;std::ifstream(argv[1])>>j;std::string mode=argv[2];if(mode!="full"&&mode!="window")throw std::runtime_error("mode");
 if(at::get_num_threads()!=16)throw std::runtime_error("explicit16 gate");
 HumotoInputOptions o;o.body_models=j["body_models"].get<std::string>();o.mano_models=j["mano_models"].get<std::string>();o.fps=j["fps"];if(mode=="window")o.window={{1,3}};
 auto result=load_humoto_hoi_input(j["root"].get<std::string>(),"synthetic/held",o);
 auto cache=umr::load_cache(std::filesystem::path(argv[1]).parent_path()/"adapter"/(mode+".npz"));size_t bad=0,total=0;
 auto check=[&](const std::vector<double>&v,const std::string&key){at::Tensor ref;for(auto&[k,a]:cache)if(k==key)ref=umr::array_tensor(a).to(at::kDouble).contiguous();if(!ref.defined()||v.size()!=size_t(ref.numel()))throw std::runtime_error(key+" dimensions");size_t nb=0;for(size_t i=0;i<v.size();++i){++total;auto b=ref.data_ptr<double>()[i];if(std::bit_cast<uint64_t>(v[i])!=std::bit_cast<uint64_t>(b)){if(nb++<2)std::cerr<<key<<" "<<i<<" "<<std::hexfloat<<v[i]<<" != "<<b<<'\n';++bad;}}std::cout<<key<<" values="<<v.size()<<" mismatch="<<nb<<'\n';};
 if(!result.body||result.raw_bodies.size()!=2||result.raw_bodies[0].poses.size()!=4||result.raw_bodies[1].poses.size()!=4||result.selected_bodies!=std::vector<size_t>{0}||result.source_fps!=24.||result.fps!=24.)throw std::runtime_error("HUMOTO body/raw semantics");
 std::vector<double> v(result.source_frames.begin(),result.source_frames.end());check(v,"source_frames");
 auto points=[&](const auto&p,std::string key){std::vector<double> v;for(auto&x:p)for(int d=0;d<3;++d)v.push_back(x[d]);check(v,key);};
 points(result.body->motion.positions,"body_positions");points(result.body->motion.rest_positions,"body_rest");v.clear();for(auto &r:result.body->motion.rotations)for(int a=0;a<3;++a)for(int b=0;b<3;++b)v.push_back(r(a,b));check(v,"body_rotations");
 for(int s=0;s<2;++s){std::string name=s?"left":"right";auto&h=result.hands[s];v.clear();for(auto&frame:h.world.vertices)for(auto&p:frame)for(int d=0;d<3;++d)v.push_back(p[d]);check(v,name+"_vertices");v.clear();for(auto&frame:h.world.keypoints)for(auto&p:frame)for(int d=0;d<3;++d)v.push_back(p[d]);check(v,name+"_joints");auto matrix=[&](const ManoMatrix&m,std::string key){check({m.data(),m.data()+m.size()},key);};matrix(h.reposing.global_orient,name+"_rot");matrix(h.reposing.hand_pose,name+"_pose");matrix(h.reposing.translation,name+"_trans");if(h.reposing_mirrored!=bool(s)||h.world.right==bool(s))throw std::runtime_error("HUMOTO side reflection");}
 std::cout<<"values="<<total<<" mismatches="<<bad<<'\n';return bad?1:0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
