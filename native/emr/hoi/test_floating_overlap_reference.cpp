#include "floating_overlap.hpp"
#include "pipeline_config.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <bit>
using namespace htmr::emr;
using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("original floating overlap fixture required");
 nlohmann::json ref;std::ifstream(argv[1])>>ref;
 std::filesystem::path root=ref.at("config_root").get<std::string>(),assets=ref.at("assets_root").get<std::string>();
 auto combined=compose_hoi_robot(root/"robots"/(ref.at("robot").get<std::string>()+".json"),root,assets);
 auto cfg=load_hoi_pipeline_config(root,combined,umr::Value::object());
 RunnerOptions options;options.config_root=root;options.assets_root=assets;
 BodyStage body(options,combined,cfg);
 auto evaluator=compose_head_evaluator(root,assets,combined);
 std::array<Matrix,2>q;for(int side=0;side<2;++side){const auto&a=ref.at("q").at(side?"left":"right");q[side].resize(a.size(),a.at(0).size());for(int t=0;t<q[side].rows();++t)for(int j=0;j<q[side].cols();++j)q[side](t,j)=a.at(t).at(j);}
 auto names=ref.at("joint_names").get<std::vector<std::string>>();auto got=floating_hand_overlap(evaluator,combined,body.bindings(),names,q,ref.at("distmax"));
 size_t bad=0;double maximum=0;for(int t=0;t<got.size();++t){double want=ref.at("expected_overlap").at(t);maximum=std::max(maximum,std::abs(got[t]-want));if(std::bit_cast<uint64_t>(got[t])!=std::bit_cast<uint64_t>(want)){++bad;std::cerr<<t<<" got "<<std::hexfloat<<got[t]<<" expected "<<want<<std::defaultfloat<<'\n';}}
 std::cout<<"values="<<got.size()<<" mismatches="<<bad<<" max_abs="<<maximum<<'\n';return bad?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
