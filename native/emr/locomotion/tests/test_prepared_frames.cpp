#include "prepared_frames.hpp"
#include <stdexcept>
int main(){using namespace htmr::emr;Eigen::MatrixXd poses=Eigen::MatrixXd::Zero(3,7);poses.col(3).setOnes();poses(1,0)=1.;poses(2,0)=3.;PreparedOptions o;o.targets={{PositionMode::Root,Eigen::Matrix3d::Identity()}};o.hips={0};o.root_smoothing=true;o.no_slip=true;o.ankle_pose_indices={{0}};o.scale={2.,2.,.1};o.fps=10.;auto out=frames_from_poses(poses,nullptr,o);if(out.size()!=3||out[1].targets[0].position.x()!=2.||out[2].root_velocity->x()!=40.||out[0].contact[0]!=0.)throw std::runtime_error("prepared frame sequence");}
