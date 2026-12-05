#pragma once
// Ported from EMR 67ad41c: geometry/rotations.py and contact/_segments.py.
// Copyright and license: see the EMR attribution in this module.
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <numbers>
#include <utility>
#include "htmr/emr/math.hpp"
namespace htmr::emr {
using Vec3=std::array<double,3>;
using Quat=std::array<double,4>; // wxyz
using Mat3=std::array<double,9>; // row major
inline double dot(Vec3 a,Vec3 b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline Vec3 scale(Vec3 a,double b){for(auto& x:a)x*=b;return a;}
inline Vec3 subtract(Vec3 a,Vec3 b){for(int i=0;i<3;++i)a[i]-=b[i];return a;}
inline Vec3 cross(Vec3 a,Vec3 b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline Mat3 transpose(Mat3 a){return {a[0],a[3],a[6],a[1],a[4],a[7],a[2],a[5],a[8]};}
inline Mat3 multiply(Mat3 a,Mat3 b){Mat3 c{};for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int k=0;k<3;++k)c[3*i+j]=std::fma(a[3*i+k],b[3*k+j],c[3*i+j]);return c;}
inline Mat3 skew(Vec3 v){return {0,-v[2],v[1],v[2],0,-v[0],-v[1],v[0],0};}
inline Mat3 axis_angle_to_matrix(Vec3 w){
 const double s=dot(w,w), t=std::sqrt(s<1e-6?1:s);
 const double a=s<1e-6?1-s/6+s*s/120:primitive_sin(t)/t;
 const double b=s<1e-6?0.5-s/24+s*s/720:(1-primitive_cos(t))/s;
 auto k=skew(w);Mat3 kk{};
#ifdef HTMR_EMR_PRIMITIVES_MKL_PROFILE
 // Pinned Linux Torch uses an unfused small batched GEMM for skew(w)^2.
 // Do not change multiply(): other callers have separate arithmetic profiles.
 for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int l=0;l<3;++l)
   kk[3*i+j]+=k[3*i+l]*k[3*l+j];
#else
 kk=multiply(k,k);
#endif
 Mat3 out{};
 for(int i=0;i<9;++i)out[i]=(i%4==0?1.:0.)+a*k[i]+b*kk[i];return out;
}
inline Quat matrix_to_quaternion(Mat3 m){
 Quat p{1+m[0]+m[4]+m[8],1+m[0]-m[4]-m[8],1-m[0]+m[4]-m[8],1-m[0]-m[4]+m[8]};
 for(auto& x:p)x=x>0?std::sqrt(x):0;
 std::array<Quat,4> rows{{{p[0]*p[0],m[7]-m[5],m[2]-m[6],m[3]-m[1]},
 {m[7]-m[5],p[1]*p[1],m[3]+m[1],m[2]+m[6]},
 {m[2]-m[6],m[3]+m[1],p[2]*p[2],m[5]+m[7]},
 {m[3]-m[1],m[2]+m[6],m[7]+m[5],p[3]*p[3]}}};
 auto i=std::max_element(p.begin(),p.end())-p.begin(); auto q=rows[i];double n=0;
 for(auto& x:q){x/=2*std::max(p[i],0.1);n+=x*x;}for(auto& x:q)x/=std::sqrt(n);return q;
}
inline Quat normalize(Quat q){double n=0;for(auto x:q)n+=x*x;for(auto& x:q)x/=std::sqrt(n);return q;}
inline Mat3 quaternion_to_matrix(Quat q){q=normalize(q);const auto [w,x,y,z]=q;return {1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)};}
inline Vec3 quaternion_to_axis_angle(Quat q){q=normalize(q);if(q[0]<0)for(auto& x:q)x=-x;Vec3 v{q[1],q[2],q[3]};double s=dot(v,v),w=std::max(q[0],0.5);double a=s<1e-6?(2/w)*(1-s/(3*w*w)):2*std::atan2(std::sqrt(s),q[0])/std::sqrt(s);return scale(v,a);}
inline Vec3 matrix_to_axis_angle(Mat3 m){return quaternion_to_axis_angle(matrix_to_quaternion(m));}
// torch.round uses ties-to-even, independent of the ambient floating-point mode.
inline double round_even(double x){double f=std::floor(x),d=x-f;return d<0.5?f:d>0.5?f+1:std::fmod(f,2)==0?f:f+1;}
inline Vec3 axis_angle_nearest(Vec3 w,Vec3 reference){double s=dot(w,w);if(s<1e-6)return w;double t=std::sqrt(s);Vec3 u=scale(w,1/t);double k=round_even((dot(u,reference)-t)/(2*std::numbers::pi));return scale(u,t+2*std::numbers::pi*k);}
inline Vec3 axis_angle_chart_difference(Vec3 w,Vec3 previous){return subtract(axis_angle_nearest(w,previous),previous);}
inline Vec3 rotation_difference_axis_angle(Vec3 w,Vec3 previous){return matrix_to_axis_angle(multiply(transpose(axis_angle_to_matrix(previous)),axis_angle_to_matrix(w)));}
inline Mat3 palm_frame_from_keypoints(Vec3 wrist,Vec3 index,Vec3 middle,Vec3 pinky){auto f=subtract(middle,wrist);f=scale(f,1/std::sqrt(dot(f,f)));auto a=subtract(pinky,index);a=subtract(a,scale(f,dot(a,f)));a=scale(a,1/std::sqrt(dot(a,a)));auto b=cross(f,a);return {f[0],a[0],b[0],f[1],a[1],b[1],f[2],a[2],b[2]};}
using Mask=std::vector<bool>;
using Rows=std::vector<std::vector<double>>;
inline std::vector<std::pair<size_t,size_t>> runs(const Mask& mask){std::vector<std::pair<size_t,size_t>> out;for(size_t i=0;i<mask.size();){if(!mask[i]){++i;continue;}auto s=i;while(i<mask.size()&&mask[i])++i;out.emplace_back(s,i);}return out;}
inline std::pair<std::vector<long>,std::vector<long>> run_bounds(const Mask& mask,const Mask& breaks={}){
 if(mask.empty())throw std::out_of_range("index 0 is out of bounds for empty mask");
 if(!breaks.empty()&&breaks.size()!=mask.size())throw std::invalid_argument("mask and breaks must have the same number of frames");
 std::vector<long> start(mask.size(),-1),end(mask.size(),-1);
 for(size_t i=0;i<mask.size();){if(!mask[i]){++i;continue;}auto s=i++;while(i<mask.size()&&mask[i]&&(breaks.empty()||!breaks[i]))++i;for(auto j=s;j<i;++j){start[j]=s;end[j]=i;}}
 return {start,end};
}
inline size_t check_rows(const Rows& values,size_t size){if(values.size()!=size)throw std::invalid_argument("values and mask frame counts differ");size_t k=values.empty()?0:values.front().size();for(auto& row:values)if(row.size()!=k)throw std::invalid_argument("ragged rows");return k;}
inline Rows segment_moving_average(const Rows& values,const Mask& active,int window,const Mask& breaks={}){
 if(window<1||window%2==0)throw std::invalid_argument("smoothing window must be a positive odd integer");auto k=check_rows(values,active.size());Rows out(values.size(),std::vector<double>(k));
 if(std::none_of(active.begin(),active.end(),[](bool x){return x;}))return out;
 auto [start,end]=run_bounds(active,breaks);Rows cumulative(values.size()+1,std::vector<double>(k));
 for(size_t i=0;i<values.size();++i)for(size_t j=0;j<k;++j)cumulative[i+1][j]=cumulative[i][j]+(active[i]?values[i][j]:0.);
 for(size_t i=0;i<values.size();++i)if(active[i]){long half=std::min({long(window/2),long(i)-start[i],end[i]-1-long(i)});for(size_t j=0;j<k;++j)out[i][j]=(cumulative[i+half+1][j]-cumulative[i-half][j])/(2*half+1);}
 return out;
}
inline Rows fill_runs(const Rows& values,const Mask& measured,const Mask& target){
 auto k=check_rows(values,target.size());if(measured.size()!=target.size())throw std::invalid_argument("measured and target frame counts differ");Rows out(values.size(),std::vector<double>(k));
 for(auto [s,e]:runs(target)){std::vector<size_t> m;for(size_t i=s;i<e;++i)if(measured[i])m.push_back(i);if(m.empty())throw std::invalid_argument("contact segment has no measured frame to fill it from");
 for(size_t i=s;i<e;++i){auto hi=std::lower_bound(m.begin(),m.end(),i);if(hi==m.begin())out[i]=values[*hi];else if(hi==m.end())out[i]=values[m.back()];else if(*hi==i)out[i]=values[i];else{auto lo=*(hi-1);for(size_t j=0;j<k;++j){double slope=(values[*hi][j]-values[lo][j])/double(*hi-lo);double value=slope*double(i-lo)+values[lo][j];if(std::isnan(value)){value=slope*double(long(i)-long(*hi))+values[*hi][j];if(std::isnan(value)&&values[lo][j]==values[*hi][j])value=values[lo][j];}out[i][j]=value;}}}
 }return out;
}
} // namespace htmr::emr
