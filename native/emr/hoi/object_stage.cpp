#include "object_stage.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
void require(bool ok,const char* message){if(!ok)throw std::invalid_argument(message);}
void valid_scene(const SceneMap& s){require(std::isfinite(s.scale) && s.offset.allFinite(),"HOI invalid scene map");}
void valid_poses(std::span<const Pose> p,size_t n){require(p.size()==n,"HOI pose frame count");for(const auto& x:p)require(x.allFinite(),"HOI nonfinite pose");}
void valid_points(std::span<const Vec3> p){require(!p.empty(),"HOI empty support vertices");for(const auto& x:p)require(x.allFinite(),"HOI nonfinite vertex");}
void valid_delta(std::span<const Vec3> delta,size_t n){require(delta.empty() || delta.size()==n,"HOI delta frame count");for(const auto& x:delta)require(x.allFinite(),"HOI nonfinite offset");}
void valid_parts(const ObjectClip& c){
  const size_t n=c.object_poses.size(); valid_poses(c.object_poses,n);
  require(n==0 || !c.parts.empty(),"HOI object has no parts");
  for(const auto& part:c.parts){valid_points(part.support_vertices);valid_poses(part.poses,n);}
}
}
SceneMap SceneMap::from_clip_params(double leg,double upper,double dz){require(std::isfinite(leg) && std::isfinite(upper) && std::isfinite(dz) && std::abs(leg-upper)<=1e-9,"HOI scene map needs uniform finite scaling");return {leg,{0,0,-dz}};}
Vec3 SceneMap::point(const Vec3& p)const{valid_scene(*this);return scale*p+offset;}
Pose SceneMap::pose(const Pose& p)const{Pose out=p;out.block<3,1>(0,3)=point(p.block<3,1>(0,3));return out;}
Points lowest_vertices(const ObjectClip& c,std::span<const Vec3> delta){
  valid_parts(c);valid_delta(delta,c.object_poses.size()); Points out(c.object_poses.size());
  for(size_t t=0;t<out.size();++t){
    double best=std::numeric_limits<double>::infinity();
    for(const auto& part:c.parts){
      Pose p=part.poses[t];if(!delta.empty())p.block<3,1>(0,3)+=delta[t];
      size_t idx=0;double z=std::numeric_limits<double>::infinity();
      for(size_t v=0;v<part.support_vertices.size();++v){const auto&x=part.support_vertices[v];const double h=htmr::emr::detail::numpy_einsum3(p(2,0),p(2,1),p(2,2),x(0),x(1),x(2))+p(2,3);if(h<z){z=h;idx=v;}}
      Vec3 low;const auto&x=part.support_vertices[idx];
      for(int k=0;k<3;++k)low(k)=htmr::emr::detail::numpy_einsum3(p(k,0),p(k,1),p(k,2),x(0),x(1),x(2))+p(k,3);
      // Strict comparison preserves original mesh order and part order for ties.
      if(low.z()<best){best=low.z();out[t]=low;}
    }
  }
  return out;
}
Vector lowest_points(const ObjectClip& c){const auto pts=lowest_vertices(c);Vector z(pts.size());for(size_t t=0;t<pts.size();++t)z(t)=pts[t].z();return z;}
Vector support_heights(const ObjectClip& c,const SceneMap& scene,std::span<const Vec3> xy){
  valid_scene(scene);require(xy.size()==c.object_poses.size(),"HOI support frame count");Vector out=Vector::Zero(xy.size());
  for(const auto& p:xy)require(p.head<2>().allFinite(),"HOI nonfinite support xy");
  if(!c.table || xy.empty())return out;
  const auto& tab=*c.table;valid_points(tab.vertices);valid_poses(tab.poses,xy.size());
  Points tv;tv.reserve(tab.vertices.size());for(const auto& p:tab.vertices)tv.push_back(p*scene.scale);
  Vec3 lo=tv[0],hi=tv[0];for(const auto& p:tv){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
  Eigen::Index thin=0;(hi-lo).minCoeff(&thin);
  const Pose first=scene.pose(tab.poses[0]);double top=-std::numeric_limits<double>::infinity();
  for(const auto& p:tv)top=std::max(top,(first.block<3,3>(0,0)*p+first.block<3,1>(0,3)).z());
  for(size_t t=0;t<xy.size();++t){const Pose p=scene.pose(tab.poses[t]);const Vec3 loc=p.block<3,3>(0,0).transpose()*(Vec3(xy[t].x(),xy[t].y(),top)-p.block<3,1>(0,3));bool over=true;for(int j=0;j<3;++j)if(j!=thin)over=over && loc(j)>=lo(j) && loc(j)<=hi(j);if(over)out(t)=top;}
  return out;
}
Vector support_lift(const ObjectClip& c,const SceneMap& s,std::span<const Vec3> delta,double margin){
  require(std::isfinite(margin) && margin>=0,"HOI invalid lift margin");
  const auto low=lowest_vertices(c,delta);const auto heights=support_heights(c,s,low);Vector lift(low.size());
  for(size_t t=0;t<low.size();++t){double v=std::max(0.,heights(t)+margin-low[t].z());lift(t)=v<=margin+1e-9?0:v;}return lift;
}
Points place_object(const ObjectClip& c,const SceneMap& s,double margin){
  valid_scene(s);const auto low=lowest_points(c);Points delta(c.object_poses.size());
  for(size_t t=0;t<delta.size();++t){const Vec3 p=c.object_poses[t].block<3,1>(0,3);Vec3 target=s.point(p);target.z()=s.scale*low(t)+s.offset.z()+(p.z()-low(t));delta[t]=target-p;}
  const auto lift=support_lift(c,s,delta,margin);for(size_t t=0;t<delta.size();++t)delta[t].z()+=lift(t);return delta;
}
std::vector<Pose> moved(std::span<const Pose> poses,std::span<const Vec3> delta){
  require(poses.size()==delta.size(),"HOI moved frame count");valid_poses(poses,poses.size());valid_delta(delta,poses.size());
  std::vector<Pose> out(poses.begin(),poses.end());for(size_t t=0;t<out.size();++t)out[t].block<3,1>(0,3)+=delta[t];return out;
}
ObjectClip rotated_clip(const ObjectClip& c,std::span<const Pose> e){
  require(c.parts.size()==1,"HOI rotated_clip requires one rigid part");valid_parts(c);valid_poses(e,c.object_poses.size());
  ObjectClip out=c;for(size_t t=0;t<e.size();++t){out.object_poses[t]=e[t]*c.object_poses[t];out.parts[0].poses[t]=e[t]*c.parts[0].poses[t];}return out;
}
std::optional<RestHold> rest_hold(const ObjectClip& c,std::span<const Pose> robot,double speed,int ramp){
  const size_t n=c.object_poses.size();valid_poses(c.object_poses,n);valid_poses(robot,n);require(std::isfinite(speed) && std::isfinite(c.fps) && c.fps>0,"HOI rest hold speed/fps");
  std::vector<bool> rest(n,false);for(size_t t=1;t<n;++t)if((c.object_poses[t].block<3,1>(0,3)-c.object_poses[t-1].block<3,1>(0,3)).norm()*c.fps<speed){rest[t-1]=rest[t]=true;}
  RestHold out{Points(n,Vec3::Zero()),Vector::Zero(n)};
  for(size_t a=0;a<n;){if(!rest[a]){++a;continue;}size_t b=a+1;while(b<n && rest[b])++b;
    if(b-a>=2){++out.runs;Vec3 mean=Vec3::Zero();for(size_t t=a;t<b;++t)mean+=robot[t].block<3,1>(0,3);mean/=b-a;
      for(size_t t=a;t<b;++t){out.offsets[t]=mean-robot[t].block<3,1>(0,3);out.weights(t)=1;}
      // Farther ramp values are identical no-ops once both ends leave the sequence.
      for(int k=1;k<=ramp && k<static_cast<int>(n);++k){const double f=1-double(k)/(double(ramp)+1);
        if(static_cast<int>(a)-k>=0 && out.weights(a-k)<f){out.offsets[a-k]=f*out.offsets[a];out.weights(a-k)=f;}
        if(b-1+k<n && out.weights(b-1+k)<f){out.offsets[b-1+k]=f*out.offsets[b-1];out.weights(b-1+k)=f;}
      }
    }a=b;
  }
  if(!out.runs)return std::nullopt;
  for(size_t t=0;t<n;++t){out.frames+=out.weights(t)==1;out.millimetres_max=std::max(out.millimetres_max,1e3*out.offsets[t].norm());}return out;
}
double distance_blend(double d,double near,double far){require(!std::isnan(d) && std::isfinite(near) && std::isfinite(far),"HOI invalid distance blend");const double x=std::clamp((d-near)/std::max(far-near,1e-9),0.,1.);return .5+.5*std::cos(std::numbers::pi*x);}
Vector contact_blend(std::span<const unsigned char> mask,int ramp){
  const int n=static_cast<int>(mask.size());Vector out=Vector::Zero(n);if(n==0)return out;
  std::vector<int> distance(n,n);int last=-n;
  for(int t=0;t<n;++t){if(mask[t])last=t;distance[t]=t-last;}last=2*n;
  for(int t=n-1;t>=0;--t){if(mask[t])last=t;distance[t]=std::min(distance[t],last-t);}
  if(std::none_of(mask.begin(),mask.end(),[](auto v){return v!=0;}))return out;
  for(int t=0;t<n;++t){if(ramp<=0)out(t)=mask[t]!=0;else out(t)=.5+.5*std::cos(std::numbers::pi*std::clamp(distance[t]/(double(ramp)+1),0.,1.));}return out;
}
}
