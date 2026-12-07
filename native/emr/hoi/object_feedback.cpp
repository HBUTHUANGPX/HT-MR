#include "object_feedback.hpp"
#include "emr/human/scipy_math.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {void require(bool ok,const char*m){if(!ok)throw std::invalid_argument(m);}}
std::optional<ObjectFeedback> object_feedback(const ObjectClip&clip,const SceneMap&scene,FeedbackMode mode,
 const std::array<std::vector<Pose>,2>&achieved,const std::array<std::vector<Pose>,2>&near,
 const Matrix&blend,std::span<const Vec3>delta,const std::optional<Matrix>&other){
 if(mode==FeedbackMode::None || clip.parts.size()!=1)return std::nullopt;
 require(mode==FeedbackMode::Shift,"HOI unknown feedback mode");const auto T=clip.object_poses.size();
 require(T>0&&blend.rows()==static_cast<Eigen::Index>(T)&&blend.cols()==2&&blend.allFinite(),"HOI feedback blend dimensions/values");
 require(!other||(other->rows()==blend.rows()&&other->cols()==2&&other->allFinite()),"HOI feedback contact dimensions/values");
 for(int s=0;s<2;++s){require(achieved[s].size()==T&&near[s].size()==T,"HOI feedback palm frames");for(size_t t=0;t<T;++t)require(achieved[s][t].allFinite()&&near[s][t].allFinite(),"HOI feedback nonfinite palm");}
 const auto low=lowest_vertices(clip,delta);const auto support=support_heights(clip,scene,low);
 ObjectFeedback out;out.transforms.resize(T,Pose::Identity());std::vector<double> shifts;
 for(size_t t=0;t<T;++t){const double held=std::clamp((low[t](2)-support(t)-.005)/.01,0.,1.);
  const double w0=blend(t,0)*held,w1=blend(t,1)*held;const int dom=w1>w0?1:0;
  const double wo=other?(*other)(t,1-dom)*held:(dom==0?w1:w0);
  const double r=std::clamp((dom==0?w0:w1)-wo,0.,1.);
  const Vec3 pivot=near[dom][t].block<3,1>(0,3),trans=(achieved[dom][t].block<3,1>(0,3)-pivot)*r;
  Mat3 relative;for(int i=0;i<3;++i)for(int j=0;j<3;++j)relative(i,j)=htmr::emr::detail::numpy_einsum3(achieved[dom][t](i,0),achieved[dom][t](i,1),achieved[dom][t](i,2),near[dom][t](j,0),near[dom][t](j,1),near[dom][t](j,2));
  const Mat3 rotation=fractional_rotation(relative,r);out.transforms[t].block<3,3>(0,0)=rotation;
  for(int k=0;k<3;++k)out.transforms[t](k,3)=(pivot(k)+trans(k))-htmr::emr::detail::numpy_einsum3(rotation(k,0),rotation(k,1),rotation(k,2),pivot(0),pivot(1),pivot(2));
  const double shift=htmr::emr::detail::scipy_norm3(trans(0),trans(1),trans(2))*1e3;
  out.shift_mm_max=std::max(out.shift_mm_max,shift);if(held>0){++out.held_frames;shifts.push_back(shift);}
 }
 if(!shifts.empty()){std::sort(shifts.begin(),shifts.end());const size_t n=shifts.size();out.shift_mm_median_held=n%2?shifts[n/2]:(shifts[n/2-1]+shifts[n/2])/2.;}
 return out;
}
}
