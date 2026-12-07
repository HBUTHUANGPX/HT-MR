#include "human_object.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
using namespace htmr::emr::hoi;
void check(bool b,const char*m){if(!b)throw std::runtime_error(m);}
template<class F>void invalid(F f){bool caught=false;try{f();}catch(const std::invalid_argument&){caught=true;}check(caught,"invalid HumanMotion chain input accepted");}
int main(int argc,char**argv){try{
 if(argc!=3)return 2;const std::filesystem::path root=argv[2];auto body=load_motion_npz(argv[1],root);const auto T=body.num_frames();auto head=load_neutral_head(root/"smplx/SMPLX_NEUTRAL.npz");
 MeshClip mesh;mesh.fps=body.fps;mesh.object_poses.resize(T,Pose::Identity());mesh.parts.push_back({Points{{0,0,0}},mesh.object_poses});ObjectGeometry geometry(mesh);
 std::array<HumanObjectHand,2> hands;for(auto&h:hands){h.floating_q=Matrix::Zero(T,6);h.world_vertices.resize(T,Points{{0,0,0}});h.contact.resize(T,0);}
 HumanObjectRobot robot;robot.leg_length=.72;robot.ankle_height=.04;std::vector<std::string>names{"head"};
 auto call=[&]{return human_object_targets(body,geometry,hands,robot,head.head,names);};
 invalid(call); // A missing local left-hand reflection must never act like identity.
 robot.left_hand_mirror=Mat3::Identity();robot.left_hand_mirror(0,0)=-1.;auto targets=call();check(targets.head_points.size()==T&&targets.object.object_poses.size()==T,"production target dimensions");
 robot.leg_length=0;invalid(call);robot.leg_length=.72;
 hands[0].floating_q.resize(T,5);invalid(call);hands[0].floating_q=Matrix::Zero(T,6);
 hands[0].world_vertices.pop_back();invalid(call);hands[0].world_vertices.resize(T,Points{{0,0,0}});
 body.positions[body.index("head")](0)=std::numeric_limits<double>::quiet_NaN();invalid(call);
 std::cout<<"native SMPLX HumanMotion object-input boundaries passed\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
