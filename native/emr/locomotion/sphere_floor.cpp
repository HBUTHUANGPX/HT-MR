#include "sphere_floor.hpp"
namespace htmr::emr {
ConstraintRows sphere_floor(const RobotKinematics&r,const RobotPose&pose,const std::vector<FloorSphere>&spheres,int max_rows,double gain,double penalty,double margin){
 Eigen::VectorXd bottom(spheres.size());Eigen::MatrixXd J(spheres.size(),r.nv());
 for(std::size_t i=0;i<spheres.size();++i){const auto&s=spheres[i];auto tf=r.frame(pose,s.link);Eigen::Vector3d p=tf.topRightCorner<3,1>()+tf.topLeftCorner<3,3>()*s.center;bottom[i]=p.z()-s.radius;J.row(i)=r.jacobian(pose,s.link,s.center).row(2);}
 return point_floor(bottom,J,gain,penalty,margin,max_rows);
}
}
