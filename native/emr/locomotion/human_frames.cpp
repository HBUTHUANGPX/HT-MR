#include "human_frames.hpp"
#include "poses.hpp"
namespace htmr::emr {
std::vector<EngineFrame> frames_from_human(const HumanMotion&m,const HumanFrameOptions&o){
 std::vector<std::optional<std::string>> rotation_names;for(auto&n:o.rotation_names)rotation_names.push_back(n);
 auto poses=human_poses(m,o.pose_names,rotation_names);const auto n=m.joint_names.size(),T=m.num_frames();
 for(const auto&chain:o.arms){int a=m.index(chain.shoulder),b=m.index(chain.elbow),c=m.index(chain.wrist);std::vector<ArmFrame> arm;for(std::size_t t=0;t<T;++t)arm.push_back({m.rotations[t*n+a],m.rotations[t*n+b],m.positions[t*n+a],m.positions[t*n+b],m.positions[t*n+c]});auto rotations=bone_arm_rotations(arm,o.forward,o.blend_degrees,chain.reference);for(std::size_t j=0;j<o.pose_names.size();++j){const auto&name=o.rotation_names.empty()?o.pose_names[j]:o.rotation_names.at(j);if(name!=chain.shoulder&&name!=chain.elbow)continue;for(std::size_t t=0;t<T;++t)poses.block<1,4>(t,j*7+3)=scipy_orthogonal_quaternion(name==chain.shoulder?rotations[t].first:rotations[t].second).transpose();}}
 auto prepared=o.prepared;prepared.fps=m.fps;
 if(!o.contact_enabled)return frames_from_poses(poses,nullptr,prepared);
 FootTrack ankles(T),toes(T);for(std::size_t t=0;t<T;++t){for(auto&name:o.ankles)ankles[t].push_back(m.positions[t*n+m.index(name)]);for(auto&name:o.toes)toes[t].push_back(m.positions[t*n+m.index(name)]);}
 auto contact=foot_contacts(ankles,toes,m.fps,o.floor_percentile,o.height_margin,o.speed_threshold);return frames_from_poses(poses,&contact,prepared);
}
}
