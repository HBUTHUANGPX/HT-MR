#include "arms.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){ArmFrame f;f.shoulder_rotation=Eigen::Matrix3d::Identity();f.elbow_rotation=Eigen::Matrix3d::Identity();f.shoulder={0,0,0};f.elbow={1,0,0};f.wrist={2,0,0};auto out=bone_arm_rotations({f});if(out.size()!=1||(out[0].first-Eigen::Matrix3d::Identity()).norm()!=0||(out[0].second-Eigen::Matrix3d::Identity()).norm()!=0)throw std::runtime_error("canonical arm rest");}
