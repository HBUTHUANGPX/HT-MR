#include "pipeline.hpp"
#include "emr/config/config.hpp"
#include "motion.hpp"
#include "result.hpp"
#include <fstream>
#include <iostream>
// Development differential runner: no claim of full EMR acceptance.
int main(int argc,char**argv){try{if(argc!=6&&argc!=7)throw std::runtime_error("usage: pipeline-replay CONFIG_ROOT ROBOT_JSON URDF MOTION.npz OUTPUT.npz [BODY_MODEL_ROOT]");std::ifstream f(argv[2]);auto robot=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));std::vector<std::string>names;for(auto&[name,v]:robot.find("joint_to_child")->entries)names.push_back(name);auto r=htmr::emr::RobotKinematics::from_urdf(argv[3],names);auto motion=htmr::emr::load_motion_npz(argv[4],argc==7?std::filesystem::path(argv[6]):std::filesystem::path{});auto config=htmr::emr::load_locomotion_config("locomotion/"+motion.human_model+"_to_"+robot.find("name")->text+".json",argv[1]);auto geometry=htmr::emr::resolve_geometry_assets(r,config,robot,argv[1]);auto output=htmr::emr::retarget_human(motion,r,config,robot,geometry);htmr::emr::LocomotionResult result;result.robot=robot.find("name")->text;result.root_link=robot.find("root_link")->text;result.joint_names=names;result.fps=motion.fps;result.q=output.q;result.meta.set("acceptance",umr::Value::string("development-unvalidated"));result.save(argv[5]);}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
