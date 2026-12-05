#include "pipeline_config.hpp"
#include <iostream>
using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("config root required");CombinedHoiRobot robot;robot.body_name="unitree_h2";robot.hand_name="unitree_dex5";
 auto cfg=load_hoi_pipeline_config(argv[1],robot);
 if(cfg.entries.size()!=124||cfg.find("hand")->text!="unitree_dex5"||cfg.find("body_config")->text!="smplx_to_unitree_h2"||cfg.find("preset")->text!="keypoints")throw std::runtime_error("original HOI defaults/robot resolution");
 auto v=umr::Value::object();v.set("not_a_setting",umr::Value::integer("1"));bool rejected=false;try{load_hoi_pipeline_config(argv[1],robot,v);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("unknown HOI setting accepted");
 v=umr::Value::object();v.set("hand",umr::Value::string("sharpa_wave"));rejected=false;try{load_hoi_pipeline_config(argv[1],robot,v);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("conflicting hand accepted");
 auto o=hoi_object_options(cfg);if(o.near_m!=.05||o.far_m!=.25||o.contact_ramp!=10||o.rest_speed!=.01)throw std::runtime_error("object option mapping");
 std::cout<<"HOI original defaults and robot resolution passed\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
