#include "pad_geometry.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("URDF path required");
 auto robot=RobotKinematics::from_urdf(argv[1],{"r","l"});BodyStageBindings binding;
 binding.default_q=Vector::Zero(robot.nq());binding.default_q[3]=1;
 binding.finger_joints={0,1};binding.wrist_links={"root","root"};binding.hand_links={std::vector<std::string>{"right"},std::vector<std::string>{"left"}};
 binding.palm_mounts[0](0,3)=.2;binding.palm_mounts[1](0,3)=-.2;
 SphereCollisionGeometry collision;collision.spheres={{"right",Vec3(0,0,.1),.01},{"left",Vec3(0,0,.1),.02}};
 std::vector<BodyStageFrame> frames(2);frames[0].fingers=Vector::Zero(2);frames[1].fingers=Vector::Constant(2,.3);
 MeshClip mesh;mesh.object_poses.resize(2,Pose::Identity());Points vertices;for(int x:{-1,1})for(int y:{-1,1})for(int z:{-1,1})vertices.emplace_back(x*.1,y*.1,z*.1);
 for(int p=0;p<3;++p)mesh.parts.push_back({vertices,mesh.object_poses});
 auto a=prepare_hoi_pad_geometry(robot,binding,collision,frames,mesh,32);
 if(a.right_count!=1||a.spheres.size()!=2||a.planes.size()!=4||a.owners!=std::vector<int>({0,1,2,0}))throw std::runtime_error("layout/power-of-two padding");
 if((a.planes[3].col(3).array()!=1000.).any())throw std::runtime_error("padding piece must be outside");
 if((a.palm_local[0][0]-a.palm_local[1][0]).norm()<.01)throw std::runtime_error("solved fingers not used by FK");
 binding.default_q.head<3>()=Vec3(3,-2,4);auto b=prepare_hoi_pad_geometry(robot,binding,collision,frames,mesh,32);
 for(size_t t=0;t<2;++t)for(size_t s=0;s<2;++s)if((a.palm_local[t][s]-b.palm_local[t][s]).norm()>1e-14)throw std::runtime_error("palm-local coordinates depend on world translation");
 frames[1].fingers.resize(1);bool rejected=false;try{prepare_hoi_pad_geometry(robot,binding,collision,frames,mesh,32);}catch(const std::invalid_argument&){rejected=true;}if(!rejected)throw std::runtime_error("accepted missing finger");
 std::cout<<"actual finger FK, local-frame invariance, owner/padding, invalid frames passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
