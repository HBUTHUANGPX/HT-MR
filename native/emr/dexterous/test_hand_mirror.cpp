#include "hand_mirror.hpp"
#include <bit>
#include <fstream>
#include <iostream>
using namespace htmr::emr;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("mirror reference required");std::ifstream f(argv[1]);std::string magic;int T,N;f>>magic>>T>>N;if(magic!="HTMIRROR01")throw std::runtime_error("mirror magic");Eigen::MatrixXd q(T,N);for(int t=0;t<T;++t)for(int j=0;j<N;++j)f>>q(t,j);size_t count=0;
 for(const std::string robot:{"sharpa_wave","unitree_dex5"}){
  auto actual=hand_left_from_mirrored(q,robot,{"Roll_12R","Roll_21R","Roll_31R","Roll_41R","Roll_51R"});
  for(int t=0;t<T;++t)for(int j=0;j<N;++j){double expected;f>>expected;if(!f||std::bit_cast<uint64_t>(expected)!=std::bit_cast<uint64_t>(actual(t,j)))throw std::runtime_error("mirror exact scalar "+std::to_string(count)+" actual="+std::to_string(actual(t,j))+" expected="+std::to_string(expected));++count;}
 }
 HandContactSourceInput source;HandObjectBody body;body.mesh.vertices={{1,2,3},{4,5,6},{7,8,9}};body.mesh.faces={{0,1,2}};body.poses={Eigen::Matrix4d::Identity()};body.poses[0](0,3)=4;source.bodies={body};auto mirrored=mirror_hand_contacts(source);if(mirrored.bodies[0].mesh.vertices[0][0]!=-1||mirrored.bodies[0].mesh.faces[0]!=Eigen::Vector3i(2,1,0)||mirrored.bodies[0].poses[0](0,3)!=-4)throw std::runtime_error("object mirror winding/world pose");
 source.bodies[0].convex_parts={{{1,2,3},{4,5,6},{7,8,9},{2,1,4}}};mirrored=mirror_hand_contacts(source);if(mirrored.bodies[0].convex_parts[0][0]!=Eigen::Vector3d(-1,2,3)||source.bodies[0].convex_parts[0][0]!=Eigen::Vector3d(1,2,3))throw std::runtime_error("convex parts mirror/source mutation");
 std::cout<<count<<" exact left-robot scalars and object mirror passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
