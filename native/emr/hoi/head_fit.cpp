#include "head_fit.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#if HTMR_HOI_ILP64
using HeadBlasInt=std::int64_t;
#else
using HeadBlasInt=int;
#endif
extern "C" double HTMR_HOI_DDOT(HeadBlasInt,const double*,HeadBlasInt,const double*,HeadBlasInt);
namespace htmr::emr::hoi {
namespace {
// np.linalg.norm on a one-dimensional float64 vector uses its BLAS dot path.
double numpy_norm(const Vec3& v){return std::sqrt(HTMR_HOI_DDOT(3,v.data(),1,v.data(),1));}
void require(bool ok,const char* message){if(!ok)throw std::invalid_argument(message);}
void bounds(std::span<const Vec3> pts,Vec3& lo,Vec3& hi){require(!pts.empty(),"HOI empty head mesh");lo=hi=pts[0];for(const auto&p:pts){require(p.allFinite(),"HOI nonfinite head vertex");lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}}
Vec3 extreme(std::span<const Vec3> pts,int axis,bool maximum){require(!pts.empty(),"HOI empty head landmark region");size_t index=0;for(size_t i=1;i<pts.size();++i)if(maximum?pts[i](axis)>pts[index](axis):pts[i](axis)<pts[index](axis))index=i;return pts[index];}
}
double neck_cut(const Vector& up,const Vector& side,double fraction,double band){
  require(up.size()>0 && up.size()==side.size() && up.allFinite() && side.allFinite(),"HOI neck slice shape/values");
  require(std::isfinite(fraction) && std::isfinite(band) && band>0,"HOI neck slice parameters");
  const double lo=up.minCoeff(),hi=up.maxCoeff(),start=lo+band,stop=lo+fraction*(hi-lo);
  if(start>=stop)return lo;
  const double count=std::ceil((stop-start)/.005);require(count<=10000000,"HOI excessive neck scan");
  // np.arange uses the representable difference (start+step)-start internally.
  const double step=(start+.005)-start;double best=start,width=std::numeric_limits<double>::infinity();
  for(int k=0;k<static_cast<int>(count);++k){const double z=start+k*step;int n=0;double a=std::numeric_limits<double>::infinity(),b=-a;
    for(int i=0;i<up.size();++i)if(std::abs(up(i)-z)<band){++n;a=std::min(a,side(i));b=std::max(b,side(i));}
    const double w=n>3?b-a:std::numeric_limits<double>::infinity();if(w<width){width=w;best=z;}
  }return best;
}
Vec3 to_robot_axes(const Vec3& p){return {p.z(),p.x(),p.y()};}
StandardHead standard_head(const Matrix& vertices,const Matrix& joints,const Matrix& weights){
  require(vertices.cols()==3 && vertices.rows()>0 && vertices.allFinite() && joints.cols()==3 && joints.rows()>24 && joints.allFinite() && weights.rows()==vertices.rows() && weights.cols()>24 && weights.allFinite(),"HOI neutral SMPL-X array shape/values");
  Points hv;for(int v=0;v<vertices.rows();++v){Eigen::Index owner=0;weights.row(v).maxCoeff(&owner);if(owner==12 || owner==15 || owner==22 || owner==23 || owner==24)hv.push_back(vertices.row(v).transpose());}
  require(!hv.empty(),"HOI no neutral head/neck vertices");Vector up(hv.size()),side(hv.size());for(size_t i=0;i<hv.size();++i){up(i)=hv[i].y();side(i)=hv[i].x();}
  const double cut=neck_cut(up,side);Points head,front;const Vec3 hj=joints.row(15).transpose();
  for(const auto&p:hv)if(p.y()>=cut){head.push_back(p);if(p.z()>hj.z()+.03)front.push_back(p);}
  StandardHead out;bounds(head,out.box_min,out.box_max);
  out.points={{"head",hj},{"jaw",joints.row(22).transpose()},{"left_eye",joints.row(23).transpose()},{"right_eye",joints.row(24).transpose()},
    {"nose",extreme(head,2,true)},{"crown",extreme(head,1,true)},{"back",extreme(head,2,false)},
    {"left_ear",extreme(head,0,true)},{"right_ear",extreme(head,0,false)},{"chin",extreme(front,1,false)}};
  out.eye_distance=numpy_norm(.5*(out.points.at("left_eye")+out.points.at("right_eye"))-hj);return out;
}
Landmarks fit_head_points(std::span<const Vec3> robot,const StandardHead& stdh){
  require(!robot.empty() && stdh.box_min.allFinite() && stdh.box_max.allFinite(),"HOI invalid head boxes");
  Vector up(robot.size()),side(robot.size());for(size_t i=0;i<robot.size();++i){require(robot[i].allFinite(),"HOI nonfinite robot head");up(i)=robot[i].z();side(i)=robot[i].y();}
  const double cut=neck_cut(up,side);Points head;for(const auto&p:robot)if(p.z()>=cut)head.push_back(p);
  Vec3 rlo,rhi;bounds(head,rlo,rhi);const Vec3 hlo=to_robot_axes(stdh.box_min),hhi=to_robot_axes(stdh.box_max);
  const Vec3 lo=hlo.cwiseMin(hhi),hi=hlo.cwiseMax(hhi),k=(rhi-rlo).cwiseQuotient((hi-lo).cwiseMax(1e-9));
  Landmarks out;for(const auto&[name,p]:stdh.points){require(p.allFinite(),"HOI nonfinite head landmark");out[name]=rlo+k.cwiseProduct(to_robot_axes(p)-lo);}return out;
}
Landmarks head_landmarks(const Landmarks& fitted,const Landmarks& labels){Landmarks out=fitted;for(const auto&[n,p]:labels){require(p.allFinite(),"HOI nonfinite head label");out[n]=p;}return out;}
Points human_head_points(const StandardHead& stdh,std::span<const std::string> names,const Vec3& head,const Mat3& rotation,const Vec3& rest,const Vec3& le,const Vec3& re){
  require(std::isfinite(stdh.eye_distance) && stdh.eye_distance>0 && head.allFinite() && rotation.allFinite() && rest.allFinite() && le.allFinite() && re.allFinite(),"HOI invalid head scale/pose");
  const double scale=numpy_norm(.5*(le+re)-rest)/stdh.eye_distance;const Vec3 origin=stdh.points.at("head");Points out;
  for(const auto& name:names){
    const Vec3 offset=(stdh.points.at(name)-origin)*scale;
    Vec3 point;
    for(int axis=0;axis<3;++axis)point(axis)=htmr::emr::detail::numpy_einsum3(
      rotation(axis,0),rotation(axis,1),rotation(axis,2),offset(0),offset(1),offset(2))+head(axis);
    out.push_back(point);
  }
  return out;
}
}
