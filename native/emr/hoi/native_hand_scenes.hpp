#pragma once
#include "dataset_inputs.hpp"
#include "hand_grab.hpp"
#include "emr/dexterous/hand_mirror.hpp"

namespace htmr::emr::hoi {
// raw_bodies carries mesh provenance; its poses may be uncropped (HUMOTO) or
// already cropped (ARCTIC). MeshClip parts are always in selected-body order
// and on the same cropped timeline as the hands.
inline std::array<HandPairInput,2> native_hoi_hand_scenes(const NativeHoiInput& input) {
 const auto frames=input.source_frames.size();
 if(input.selected_bodies.empty()||input.selected_bodies.size()!=input.object.parts.size())
  throw std::invalid_argument("HOI selected bodies/parts mismatch");
 HandContactSourceInput contact;contact.kind=HandContactKind::Proximity;
 for(size_t part=0;part<input.selected_bodies.size();++part){
  const auto id=input.selected_bodies[part];
  if(id>=input.raw_bodies.size())throw std::invalid_argument("HOI selected raw body index");
  const auto& mesh=input.raw_bodies[id].mesh;
  const auto& poses=input.object.parts.at(part).poses;
  if(poses.size()!=frames)throw std::invalid_argument("HOI cropped part/hand frame mismatch");
  HandObjectBody object;object.mesh.vertices=mesh.vertices;object.mesh.faces=mesh.faces;
  object.poses=poses;contact.bodies.push_back(std::move(object));
 }
 std::array<HandPairInput,2> scenes;
 for(int side=0;side<2;++side){
  const auto& hand=input.hands[side];
  if(hand.world.vertices.size()!=frames||hand.world.keypoints.size()!=frames)
   throw std::invalid_argument("HOI cropped hand frame mismatch");
  scenes[side].human=mano_hand_input(hand.world,hand.rest,input.fps);
  scenes[side].contact=contact;
 }
 scenes[1].human=mirror_hand_scene(scenes[1].human);
 scenes[1].contact=mirror_hand_contacts(contact);
 return scenes;
}
}
