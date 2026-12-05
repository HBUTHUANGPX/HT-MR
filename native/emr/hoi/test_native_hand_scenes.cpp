#include "native_hand_scenes.hpp"
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage: grab-root models");
 std::filesystem::path root=argv[1];
 auto grab=load_grab_hoi_input(root/"s1/fixture.npz",root,argv[2],root/"mano");
 if(grab.source_frames.size()<4)throw std::runtime_error("requires four-frame raw hand fixture");
 NativeHoiInput in;in.fps=grab.body.fps;in.source_frames={1,2};
 for(int s=0;s<2;++s){in.hands[s].world=grab.hands[s];in.hands[s].rest=grab.rest_hands[s];
  in.hands[s].world.vertices={grab.hands[s].vertices[1],grab.hands[s].vertices[2]};
  in.hands[s].world.keypoints={grab.hands[s].keypoints[1],grab.hands[s].keypoints[2]};}
 for(int k=0;k<3;++k){NativeHoiRawBody b;b.mesh=grab.object_mesh;
  b.mesh.vertices[0].x()+=k;
  for(int t=0;t<4;++t){auto p=Pose::Identity().eval();p(0,3)=10*k+t;p(1,3)=.25*(t+1);b.poses.push_back(p);}
  in.raw_bodies.push_back(b);}
 in.selected_bodies={2,0};
 for(auto id:in.selected_bodies)in.object.parts.push_back({in.raw_bodies[id].mesh.vertices,{in.raw_bodies[id].poses[1],in.raw_bodies[id].poses[2]}});
 auto verify=[&](){auto scenes=native_hoi_hand_scenes(in);
  for(int side=0;side<2;++side){
   if(scenes[side].human.motion.num_frames()!=2)throw std::runtime_error("window hand length");
   for(int part=0;part<2;++part){const auto& actual=scenes[side].contact.bodies.at(part);
    if(actual.poses.size()!=2)throw std::runtime_error("uncropped contact poses");
    HandContactSourceInput expected;HandObjectBody b;b.mesh.vertices=in.raw_bodies[in.selected_bodies[part]].mesh.vertices;b.mesh.faces=in.raw_bodies[in.selected_bodies[part]].mesh.faces;b.poses=in.object.parts[part].poses;expected.bodies.push_back(b);
    if(side)expected=mirror_hand_contacts(expected);
    for(int t=0;t<2;++t)if((actual.poses[t].array()!=expected.bodies[0].poses[t].array()).any())throw std::runtime_error("selected/window/mirror poses");
    if((actual.mesh.vertices[0].array()!=expected.bodies[0].mesh.vertices[0].array()).any())throw std::runtime_error("selected mesh order");
   }
  }
 };
 verify(); // HUMOTO full raw timeline.
 for(auto&b:in.raw_bodies)b.poses={b.poses[1],b.poses[2]};
 in.source_frames={101,102};verify(); // ARCTIC cropped raw timeline: do not re-index.
 auto rejects=[&](){try{native_hoi_hand_scenes(in);}catch(const std::invalid_argument&){return;}throw std::runtime_error("malformed scene accepted");};
 in.object.parts[0].poses.pop_back();rejects();in.object.parts[0].poses.push_back(Pose::Identity());
 in.selected_bodies[0]=99;rejects();in.selected_bodies[0]=2;
 in.object.parts.pop_back();rejects();
 std::cout<<"window scenes: both hands, selected order, full/cropped raw poses and dimension rejection passed\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
