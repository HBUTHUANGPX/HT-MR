#include "hand_grab.hpp"
#include "emr/dexterous/hand_mirror.hpp"
namespace htmr::emr::hoi {
std::array<HandPairInput,2> grab_hand_scenes(const GrabHoiInput& input){
 const auto hands=grab_hand_inputs(input);
 if(input.object.object_poses.size()!=input.source_frames.size()||input.object_mesh.vertices.empty()||input.object_mesh.faces.empty())
  throw std::invalid_argument("GRAB hand scenes: raw object topology/poses missing");
 std::array<HandPairInput,2> out;
 HandContactSourceInput contact;contact.kind=HandContactKind::Proximity;
 HandObjectBody body;body.mesh.vertices=input.object_mesh.vertices;body.mesh.faces=input.object_mesh.faces;
 body.poses=input.object.object_poses;contact.bodies.push_back(std::move(body));
 out[0].human=hands[0];out[0].contact=contact;
 out[1].human=mirror_hand_scene(hands[1]);out[1].contact=mirror_hand_contacts(contact);
 return out;
}
}
