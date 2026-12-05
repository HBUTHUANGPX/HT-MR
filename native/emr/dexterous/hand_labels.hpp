#pragma once
#include "human_preparation.hpp"
namespace htmr::emr {
namespace hoi { struct NativeManoSequence; struct NativeManoRest; }
using HandKeypoints=std::array<Eigen::Vector3d,21>;
struct HandSurfaceLabels {
 std::vector<int> regions;
 std::vector<bool> palmar;
 std::array<int,5> apex_vertices{};
};
// Source ManoAdapter.reference_labels: 16-part skinning argmax, wrist=0,
// index/middle/pinky/ring/thumb each three consecutive parts starting at 1.
HandSurfaceLabels label_mano_hand_surface(const HandPoints& flat_vertices,
 const HandKeypoints& flat_keypoints,const std::vector<Eigen::Vector3i>& faces,
 const std::vector<int>& skinning_parts,const std::string& side="right");
NativeHumanHandInput make_native_hand_input(const std::vector<HandKeypoints>&,
 std::vector<HandPoints> vertices,std::vector<Eigen::Vector3i> faces,
 const HandSurfaceLabels&,double fps=30.);
NativeHumanHandInput mano_hand_input(const hoi::NativeManoSequence&,
 const hoi::NativeManoRest&,double fps=30.);
}
