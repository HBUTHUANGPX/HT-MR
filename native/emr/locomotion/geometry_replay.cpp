#include "geometry_assets.hpp"
#include "emr/config/config.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
int main(int argc,char**argv){try{if(argc!=2)return 2;std::filesystem::path root=argv[1];std::ifstream f(root/"configs/emr/robots/unitree_g1.json");auto robot=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));std::vector<std::string>names;for(auto&[n,v]:robot.find("joint_to_child")->entries)names.push_back(n);auto r=htmr::emr::RobotKinematics::from_urdf((root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf").string(),names);auto config=htmr::emr::load_locomotion_config("locomotion/soma_to_unitree_g1.json",root/"configs/emr");auto g=htmr::emr::resolve_geometry_assets(r,config,robot,root/"configs/emr");std::cout<<std::setprecision(17);std::cout<<g.capsules.size()<<' '<<g.capsule_pairs.size()<<' '<<g.floor_spheres.size()<<' '<<g.floor_points.size()<<' '<<g.body_points.size()<<' '<<g.feet.size()<<'\n';for(auto&p:g.capsule_pairs)std::cout<<p.a<<' '<<p.b<<' '<<p.margin<<'\n';}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
