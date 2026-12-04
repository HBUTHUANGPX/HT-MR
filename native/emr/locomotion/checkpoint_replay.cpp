#include "pipeline.hpp"
#include "../config/config.hpp"
#include "soma.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
int main(int argc,char**argv){try{if(argc!=3)return 2;std::filesystem::path root=argv[1];std::ifstream f(root/"configs/emr/robots/unitree_g1.json");auto robot=umr::parse_json(std::string(std::istreambuf_iterator<char>(f),{}));std::vector<std::string>names;for(auto&[n,v]:robot.find("joint_to_child")->entries)names.push_back(n);auto r=htmr::emr::RobotKinematics::from_urdf((root/"native/emr/kinematics/fixtures/g1_29dof_rev_1_0.urdf").string(),names);auto config=htmr::emr::load_locomotion_config("locomotion/soma_to_unitree_g1.json",root/"configs/emr");auto m=htmr::emr::load_prepared_soma_npz(argv[2]);auto geometry=htmr::emr::resolve_geometry_assets(r,config,robot,root/"configs/emr");auto settings=htmr::emr::configure_engine(r,config,robot,m.fps,geometry);auto options=htmr::emr::configure_human_frames(m,r,config,robot,settings);auto frames=htmr::emr::frames_from_human(m,options);std::cout<<std::setprecision(17);for(auto&frame:frames){for(auto&t:frame.targets){for(auto v:t.position)std::cout<<v<<' ';for(int i=0;i<3;++i)for(int j=0;j<3;++j)std::cout<<t.rotation(i,j)<<' ';}for(auto v:frame.contact)std::cout<<v<<' ';if(frame.root_velocity)for(auto v:*frame.root_velocity)std::cout<<v<<' ';std::cout<<'\n';}
 Eigen::VectorXd q=Eigen::VectorXd::Zero(r.nq());q.head(3)=frames[0].targets.at(options.prepared.root).position;q.segment(3,4)=htmr::emr::frax_matrix_quaternion(frames[0].targets.at(options.prepared.root).rotation);auto l=htmr::emr::linearize_frame(r,q,frames[0],settings);
 auto matrix=[](const Eigen::MatrixXd&a){for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j)std::cout<<a(i,j)<<' ';std::cout<<'\n';};matrix(q);matrix(l.qp.P);matrix(l.qp.c);matrix(l.qp.G);matrix(l.qp.h);std::cout<<l.cost<<'\n';
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
