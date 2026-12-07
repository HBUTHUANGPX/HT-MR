#include "emr/profiling.hpp"
// frax f5e87ab FrameTask and rotation_utils.orientation_error_quat.
#include "frame_task.hpp"
#include <stdexcept>
#include <cmath>
namespace htmr::emr {
Eigen::Vector4d frax_matrix_quaternion(const Eigen::Matrix3d&R){
 const double tr=R(0,0)+R(1,1)+R(2,2),ww=1.+tr,xx=1.+2.*R(0,0)-tr,yy=1.+2.*R(1,1)-tr,zz=1.+2.*R(2,2)-tr;
 const double wx=R(2,1)-R(1,2),wy=R(0,2)-R(2,0),wz=R(1,0)-R(0,1),xy=R(0,1)+R(1,0),xz=R(0,2)+R(2,0),yz=R(1,2)+R(2,1);
 Eigen::Vector4d q;
 if(ww>=xx&&ww>=yy&&ww>=zz)q<<ww,wx,wy,wz;else if(xx>=yy&&xx>=zz)q<<wx,xx,xy,xz;else if(yy>=zz)q<<wy,xy,yy,yz;else q<<wz,xz,yz,zz;
 return q/std::sqrt(std::fma(q[3],q[3],std::fma(q[2],q[2],std::fma(q[0],q[0],q[1]*q[1]))));
}
TaskRows frame_task(const std::vector<TrackedFrame>&frames){HTMR_PROFILE_SCOPE("rows.frame_task");
 if(frames.empty())throw std::invalid_argument("FrameTask needs frames");const auto nv=frames[0].Jv.cols();TaskRows t{Eigen::MatrixXd(frames.size()*6,nv),Eigen::VectorXd(frames.size()*6),Eigen::VectorXd(frames.size()*6)};
 for(std::size_t i=0;i<frames.size();++i){const auto&f=frames[i];if(f.Jv.rows()!=3||f.Jw.rows()!=3||f.Jv.cols()!=nv||f.Jw.cols()!=nv)throw std::invalid_argument("frame Jacobian dimensions");
 const auto row=i*6;t.J.middleRows(row,3)=f.Jv;t.J.middleRows(row+3,3)=f.Jw;
 t.desired.segment(row,3)=-f.gain_position*(f.position-f.target);
 Eigen::Matrix3d error_rotation;
#if defined(__linux__) && defined(__x86_64__)
 // The compiled FrameTask's batched three-term dot contracts in index order.
 for(int a=0;a<3;++a)for(int b=0;b<3;++b){
   double value=0.;for(int k=0;k<3;++k)value=std::fma(f.rotation(a,k),f.target_rotation(b,k),value);
   error_rotation(a,b)=value;
 }
#else
 error_rotation=f.rotation*f.target_rotation.transpose();
#endif
 const auto q=frax_matrix_quaternion(error_rotation);
 t.desired.segment(row+3,3)=-f.gain_rotation*(2.*(q[0]<0.?-1.:1.)*q.tail(3));
 t.weight.segment(row,3).setConstant(f.weight_position);t.weight.segment(row+3,3).setConstant(f.weight_rotation);
 }return t;
}
}
