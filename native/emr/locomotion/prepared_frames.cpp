#include "prepared_frames.hpp"
#include "smoothing.hpp"
#include "emr/human/scipy_math.hpp"
#include "htmr/emr/preprocess.hpp"
#include <stdexcept>
namespace htmr::emr {
namespace {
Eigen::Matrix3d scipy_matrix(Eigen::Vector4d q){double norm=detail::scipy_norm4(q[1],q[2],q[3],q[0]);q/=norm;double w=q[0],x=q[1],y=q[2],z=q[3],xx=x*x,yy=y*y,zz=z*z,ww=w*w;Eigen::Matrix3d R;R<<xx-yy-zz+ww,2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),-xx+yy-zz+ww,2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),-xx-yy+zz+ww;return R;}

Eigen::Matrix3d quaternion_matrix(Eigen::Vector4d q){double norm=std::sqrt(std::fma(q[3],q[3],std::fma(q[2],q[2],std::fma(q[0],q[0],q[1]*q[1]))));q/=norm;double w=q[0],x=q[1],y=q[2],z=q[3];Eigen::Matrix3d R;R<<std::fma(-2*z,z,std::fma(-2*y,y,1.)),std::fma(2*x,y,-2*z*w),std::fma(2*x,z,2*y*w),std::fma(2*x,y,2*z*w),std::fma(-2*z,z,std::fma(-2*x,x,1.)),std::fma(2*y,z,-2*x*w),std::fma(2*x,z,-2*y*w),std::fma(2*y,z,2*x*w),std::fma(-2*y,y,std::fma(-2*x,x,1.));return R;}
}

std::vector<EngineFrame> frames_from_poses(const Eigen::MatrixXd&input,const std::vector<std::vector<bool>>*contact,const PreparedOptions&o){
 if(input.cols()%7)throw std::invalid_argument("poses must have xyz/wxyz groups");
 if(contact&&contact->size()!=static_cast<std::size_t>(input.rows()))throw std::invalid_argument("contact frame count");
 auto poses=smooth_poses(input,1./o.fps,o.sigma_position,o.sigma_rotation);
 if(contact&&o.target_lock_frames>0)for(std::size_t foot=0;foot<o.ankle_pose_indices.size();++foot){const auto&idx=o.ankle_pose_indices[foot];if(idx.empty())continue;std::vector<bool>mask;for(const auto&frame:*contact)mask.push_back(frame.at(foot));Eigen::MatrixXd xy=poses.middleCols(idx.front()*7,2);auto locked=stance_targets(xy,mask,o.min_frames,o.target_lock_frames,o.target_lock_settle);Eigen::MatrixXd offset=locked-xy;for(int i:idx)poses.middleCols(i*7,2)+=offset;}
 std::vector<std::vector<double>> weights;if(contact&&o.no_slip)weights=contact_weights(*contact,o.min_frames,o.blend_frames,o.ramp_in_frames);
 std::vector<EngineFrame> out(input.rows());Eigen::Vector3d previous;
 for(int t=0;t<input.rows();++t){std::vector<HumanPose>human;for(int j=0;j<input.cols()/7;++j)human.push_back({poses.block<1,3>(t,j*7).transpose(),quaternion_matrix(poses.block<1,4>(t,j*7+3).transpose())});out[t].targets=targets(human,o.targets,o.hips,o.root_offset,o.scale,o.target_context,t,input.rows());if(o.no_slip){out[t].contact=Eigen::VectorXd::Zero(o.ankle_pose_indices.size());if(contact)for(std::size_t f=0;f<weights[t].size();++f)out[t].contact[f]=weights[t][f];}if(o.root_smoothing){Eigen::Vector3d hips=Eigen::Vector3d::Zero();for(int i:o.hips)hips+=poses.block<1,3>(t,i*7).transpose();hips/=static_cast<double>(o.hips.size());Eigen::Matrix3d a=scipy_matrix(poses.block<1,4>(t,o.root*7+3).transpose()),rotation;const auto&b=o.targets.at(o.root).rotation_offset;for(int i=0;i<3;++i)for(int j=0;j<3;++j){double sum=0.;for(int k=0;k<3;++k)sum=std::fma(a(i,k),b(k,j),sum);rotation(i,j)=sum;}Eigen::Vector3d offset;for(int i=0;i<3;++i)offset[i]=std::fma(rotation(i,2),o.root_offset[2],std::fma(rotation(i,1),o.root_offset[1],rotation(i,0)*o.root_offset[0]));Eigen::Vector3d current=o.scale.leg*hips+offset;current.z()-=o.scale.drop;
out[t].root_velocity=t?Eigen::Vector3d((current-previous)*o.fps):Eigen::Vector3d::Zero();previous=current;}}
 return out;
}
}
