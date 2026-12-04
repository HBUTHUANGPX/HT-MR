#include "capsules.hpp"
#include "geometry.hpp"
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
CapsuleRows capsule_rows(const RobotKinematics&r,const RobotPose&pose,const std::vector<Capsule>&caps,const std::vector<CapsulePair>&pairs,int max_rows,double gain,double penalty){
 if(caps.empty()||pairs.empty())throw std::invalid_argument("capsules and pairs required");std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>>ends,closest;
 for(const auto&c:caps){auto T=r.frame(pose,c.link);ends.emplace_back(T.topRightCorner<3,1>()+T.topLeftCorner<3,3>()*c.p0,T.topRightCorner<3,1>()+T.topLeftCorner<3,3>()*c.p1);}
 CapsuleRows out;out.clearance.resize(pairs.size());out.selected.resize(pairs.size());std::iota(out.selected.begin(),out.selected.end(),0);
 for(std::size_t i=0;i<pairs.size();++i){auto p=pairs[i];auto points=segment_closest_points(ends.at(p.a).first,ends.at(p.a).second,ends.at(p.b).first,ends.at(p.b).second);closest.push_back(points);double distance=std::sqrt(std::max((points.second-points.first).squaredNorm(),1e-18));out.clearance[i]=distance-(caps.at(p.a).radius+caps.at(p.b).radius+p.margin);}
 if(max_rows>=0&&max_rows<static_cast<int>(pairs.size())){std::stable_sort(out.selected.begin(),out.selected.end(),[&](int a,int b){return out.clearance[a]<out.clearance[b];});out.selected.resize(max_rows);}
 out.rows={Eigen::MatrixXd(out.selected.size(),r.nv()),Eigen::VectorXd(out.selected.size()),Eigen::VectorXd::Constant(out.selected.size(),penalty)};
 for(std::size_t row=0;row<out.selected.size();++row){int i=out.selected[row];const auto pair=pairs[i];const auto[pa,pb]=closest[i];Eigen::Vector3d diff=pb-pa,n=diff/std::sqrt(std::max(diff.squaredNorm(),1e-18));
 auto point_jac=[&](int index,const Eigen::Vector3d&point){const auto&c=caps[index];const auto T=r.frame(pose,c.link);const Eigen::Vector3d offset=point-T.topRightCorner<3,1>();auto origin=r.jacobian(pose,c.link);Eigen::MatrixXd J=origin.topRows(3);for(int col=0;col<J.cols();++col){Eigen::Vector3d angular=origin.block<3,1>(3,col);J.col(col)+=angular.cross(offset);}return J;};
 out.rows.G.row(row)=-n.transpose()*(point_jac(pair.b,pb)-point_jac(pair.a,pa));out.rows.h[row]=gain*out.clearance[i];}
 return out;
}
}
