#include "result.hpp"
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=2)return 2;auto result=htmr::emr::LocomotionResult::load(argv[1]);
 if(result.q.rows()!=3||result.q.cols()!=36||!result.q.allFinite()||result.robot!="unitree_g1"||result.joint_names.size()!=29)throw std::runtime_error("CLI result shape/identity");
 if(result.meta.find("human_model")->text!="soma"||result.meta.find("config")->text!="locomotion/soma_to_unitree_g1.json"||result.meta.find("robot_config")->text!="robots/unitree_g1.json")throw std::runtime_error("CLI result provenance");
 if(result.meta.find("acceptance")||result.meta.find("clip_params")->entries.size()!=6||result.timing.find("batch_frames")->real!=3.||result.timing.find("batch_padded_frames")->real!=8.)throw std::runtime_error("CLI result metadata/timing");
 std::cout<<"CLI NPZ decoded with native reader\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
