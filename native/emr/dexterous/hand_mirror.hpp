#pragma once
#include "hand_mapping.hpp"
namespace htmr::emr {
Eigen::MatrixXd hand_left_from_mirrored(const Eigen::MatrixXd&,
 const std::string& robot="sharpa_wave",const std::vector<std::string>& joint_names={});
NativeHumanHandInput mirror_hand_scene(const NativeHumanHandInput&);
HandContactSourceInput mirror_hand_contacts(const HandContactSourceInput&);
// SciPy rotation convention used by the moving-object filter reference.
Eigen::Matrix3d hand_card_rotation(const Eigen::Vector3d&);
}
