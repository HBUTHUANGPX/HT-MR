#include "body_stage.hpp"
#include <nlohmann/json.hpp>
#include <bit>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=4)throw std::invalid_argument("fixture config-root assets-root");
 std::ifstream input(argv[1]);if(!input)throw std::runtime_error("cannot open original palm fixture");nlohmann::json ref;input>>ref;
 std::filesystem::path root=argv[2];auto robot=compose_hoi_robot(root/"robots/unitree_g1_sharpa_wave.json",root,argv[3]);RunnerOptions options;options.config_root=root;BodyStage body(options,robot,umr::Value::object());size_t values=0,differences=0;
 for(const auto&sample:ref.at("cases")){const auto&source=sample.at("q");Matrix q(source.size(),body.robot().nq());for(int t=0;t<q.rows();++t){if(source[t].size()!=static_cast<size_t>(q.cols()))throw std::runtime_error("original q shape");for(int j=0;j<q.cols();++j)q(t,j)=source[t][j].get<double>();}auto palms=body.palm_poses(q);
 for(size_t t=0;t<palms.size();++t)for(int s=0;s<2;++s)for(int i=0;i<4;++i)for(int j=0;j<4;++j){double actual=palms[t][s](i,j),expected=sample.at("achieved").at(t).at(s).at(i).at(j).get<double>();++values;if(std::bit_cast<uint64_t>(actual)!=std::bit_cast<uint64_t>(expected)){if(differences<8)std::cout<<sample.at("name")<<" ["<<t<<","<<s<<","<<i<<","<<j<<"] "<<std::hexfloat<<actual<<" != "<<expected<<std::defaultfloat<<'\n';++differences;}}
 }
 std::cout<<"original palm RowProgram values="<<values<<" differences="<<differences<<'\n';return differences?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
