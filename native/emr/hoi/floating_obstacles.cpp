#include "floating_obstacles.hpp"
#include "object_geometry.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
std::vector<HandObjectConvexBody> floating_hand_obstacles(const DexterousHandModel&model,
 const Eigen::MatrixXd&q,const Eigen::Matrix3d&mirror){
 if(!mirror.allFinite()||(mirror*mirror-Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff()>1e-14)
  throw std::invalid_argument("HOI invalid hand local reflection");
 std::vector<std::vector<Eigen::Matrix4d>>poses;hand_float_capsules(model,q,false,&poses);
 const auto&g=model.geometry();std::vector<HandObjectConvexBody>out;
 for(size_t first=0;first<g.surface.size();){size_t last=first+1;while(last<g.surface.size()&&g.surface[last].link==g.surface[first].link)++last;
  if(last-first>=4){Points points;for(size_t i=first;i<last;++i)points.push_back(g.surface[i].point.cast<float>().cast<double>());auto hull=hull_support(points);if(hull.degenerate)throw std::invalid_argument("HOI other-hand surface hull is degenerate");HandObjectConvexBody body;
   Points reflected;for(const auto&p:hull.vertices){Vec3 v;for(int j=0;j<3;++j){double sum=0;for(int k=0;k<3;++k)sum=std::fma(p[k],mirror(k,j),sum);v[j]=sum;}reflected.push_back(v);}body.parts.push_back(std::move(reflected));
   const int link=g.surface[first].link;Eigen::Matrix4d left=Eigen::Matrix4d::Identity(),right=Eigen::Matrix4d::Identity();left(0,0)=-1;right.topLeftCorner<3,3>()=mirror;
   for(const auto&row:poses){Eigen::Matrix4d a,b;const auto&p=row.at(link);for(int i=0;i<4;++i)for(int j=0;j<4;++j){double sum=0;for(int k=0;k<4;++k)sum=std::fma(left(i,k),p(k,j),sum);a(i,j)=sum;}for(int i=0;i<4;++i)for(int j=0;j<4;++j){double sum=0;for(int k=0;k<4;++k)sum=std::fma(a(i,k),right(k,j),sum);b(i,j)=sum;}body.poses.push_back(b);}
   out.push_back(std::move(body));
  }first=last;
 }
 return out;
}
void inflate_floating_obstacles(std::vector<DexterousHandFrame>&frames,const HandObjectPartsTrace&trace,
 size_t object_bodies,int width,double grow){
 if(width<=0||!std::isfinite(grow)||grow<0||trace.body_ids.size()!=trace.reduced.size())throw std::invalid_argument("HOI obstacle inflation dimensions");
 for(auto&frame:frames){if(frame.object_planes.size()!=trace.reduced.size()*width)throw std::invalid_argument("HOI obstacle plane frame dimensions");for(size_t p=0;p<trace.reduced.size();++p)if(trace.body_ids[p]>=static_cast<int>(object_bodies))for(size_t h=0;h<trace.reduced[p].planes.size();++h){auto&plane=frame.object_planes[p*width+h];const auto&n=trace.reduced[p].planes[h].normal;plane.offset-=grow*std::sqrt((n[0]*n[0]+n[1]*n[1])+n[2]*n[2]);}frame.object_radius+=grow;}
}
}
