#include "pad_targets.hpp"
#include "numpy_gaussian.hpp"
#include "emr/dexterous/numpy_profile.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
void need(bool ok,const char*s){if(!ok)throw std::invalid_argument(s);}
Vec3 mv(const Mat3&r,const Vec3&p){Vec3 o;for(int i=0;i<3;++i)o[i]=(r(i,0)*p[0]+r(i,2)*p[2])+r(i,1)*p[1];return o;}
Vec3 point(const Pose&r,const Vec3&p){return mv(r.topLeftCorner<3,3>(),p)+r.topRightCorner<3,1>();}
double median(std::vector<double> v){std::sort(v.begin(),v.end());auto n=v.size();return n%2?v[n/2]:(v[n/2-1]+v[n/2])/2.;}
}
HoiWorldPlanes hoi_world_planes(const std::vector<Matrix>&eq,std::span<const int>owner,const std::vector<std::vector<Pose>>&poses){
 need(eq.size()==owner.size(),"HOI planes owner dimensions");size_t T=poses.empty()?0:poses.front().size();for(auto&p:poses)need(p.size()==T,"HOI part frame mismatch");HoiWorldPlanes out(T);
 for(size_t t=0;t<T;++t)for(size_t p=0;p<eq.size();++p){need(owner[p]>=0&&owner[p]<static_cast<int>(poses.size())&&eq[p].cols()==4,"HOI invalid local planes");const auto&P=poses[owner[p]][t];Matrix world(eq[p].rows(),4);
  for(int h=0;h<eq[p].rows();++h){Vec3 n=mv(P.topLeftCorner<3,3>(),eq[p].row(h).head<3>().transpose());world.row(h).head<3>()=n.transpose();double dot=(n[0]*P(0,3)+n[1]*P(1,3))+n[2]*P(2,3);world(h,3)=std::abs(eq[p](h,3))>=1e3-1e-9?eq[p](h,3):eq[p](h,3)-dot;}
  out[t].push_back(std::move(world));
 }return out;
}
HoiPadSelection select_hoi_pads(const std::vector<std::vector<Vec3>>&local,std::span<const double>radii,size_t nr,
 const std::array<std::vector<Pose>,2>&palms,const Matrix&contact,const Matrix&blend,const HoiWorldPlanes&planes,
 int count,double near,double far,double sigma){
 const size_t T=local.size(),N=radii.size();need(T>0&&nr<=N&&count>0&&far>near&&planes.size()==T&&palms[0].size()==T&&palms[1].size()==T&&contact.rows()==static_cast<int>(T)&&contact.cols()==2&&blend.rows()==static_cast<int>(T)&&blend.cols()==2,"HOI pad selection dimensions");
 Matrix gap(T,N);for(size_t t=0;t<T;++t){need(local[t].size()==N&&!planes[t].empty(),"HOI empty pad geometry");for(size_t i=0;i<N;++i){Vec3 x=point(palms[i<nr?0:1][t],local[t][i]);double g=std::numeric_limits<double>::infinity();for(auto&p:planes[t]){need(p.cols()==4&&p.rows()>0,"HOI pad plane dimensions");double d=-std::numeric_limits<double>::infinity();for(int h=0;h<p.rows();++h)d=std::max(d,((x[0]*p(h,0)+x[1]*p(h,1))+x[2]*p(h,2))+p(h,3));g=std::min(g,d);}gap(t,i)=g-radii[i];}}
 HoiPadSelection out;out.palm_local.resize(T);std::vector<Vector> weights;
 for(int side=0;side<2;++side){size_t first=side?nr:0,last=side?N:nr;std::vector<double> scores(last-first);
  for(size_t i=first;i<last;++i){double hits=0;std::vector<double> samples(T);for(size_t t=0;t<T;++t){bool on=contact(t,side)>0;hits+=(on&&gap(t,i)<near)?1:0;samples[t]=on?gap(t,i):far;}scores[i-first]=-(hits+1e-6*(-median(samples)));}
  auto order=hand_numpy::argsort(scores);
  for(size_t rank=0;rank<std::min(size_t(count),order.size());++rank){size_t i=first+order[rank];out.sphere_indices.push_back(i);out.sides.push_back(side);Vector w(T);for(size_t t=0;t<T;++t){out.palm_local[t].push_back(local[t][i]);w[t]=std::clamp((far-gap(t,i))/(far-near),0.,1.)*blend(t,side);}weights.push_back(std::move(w));}
 }
 out.weights.resize(T,weights.size());for(size_t i=0;i<weights.size();++i)out.weights.col(i)=weights[i];if(sigma>0)out.weights=numpy_gaussian_filter(out.weights,sigma);return out;
}
void attach_hoi_pads(std::vector<BodyStageFrame>&frames,const HoiPadSelection&pads,const std::vector<CollisionSphere>&spheres,
 const std::array<std::vector<Pose>,2>&near,const HoiWorldPlanes&planes,std::span<const Pose>feedback,std::span<const Vec3>hold,bool weights){
 size_t T=frames.size(),N=pads.sphere_indices.size();need(pads.palm_local.size()==T&&pads.weights.rows()==static_cast<int>(T)&&pads.weights.cols()==static_cast<int>(N)&&pads.sides.size()==N&&planes.size()==T&&near[0].size()==T&&near[1].size()==T&&(feedback.empty()||feedback.size()==T)&&(hold.empty()||hold.size()==T),"HOI pad attachment dimensions");
 for(size_t t=0;t<T;++t){need(pads.palm_local[t].size()==N,"HOI pad local dimensions");auto&f=frames[t];f.pads.resize(N);for(size_t i=0;i<N;++i){int ix=pads.sphere_indices[i],sd=pads.sides[i];need(ix>=0&&ix<static_cast<int>(spheres.size())&&(sd==0||sd==1),"HOI pad index");auto&p=f.pads[i];p.link=spheres[ix].link;p.local=spheres[ix].center;p.target=point(near[sd][t],pads.palm_local[t][i]);if(!feedback.empty())p.target=point(feedback[t],p.target);if(!hold.empty())p.target+=hold[t];if(weights)p.weight=pads.weights(t,i);}f.object_planes=planes[t];}
}
}
