#include "contacts.hpp"
#include "htmr/emr/preprocess.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#if defined(__linux__) && defined(__x86_64__)
#include <immintrin.h>
extern "C" __m512d htmr_emr_svml_pow8_ha(__m512d, __m512d);
#endif
namespace htmr::emr {
namespace {
#if defined(__linux__) && defined(__x86_64__)
__attribute__((target("avx512f"))) void numpy_cube(std::vector<double>& x) {
 for(std::size_t i=0;i<x.size();i+=8){
  const auto n=std::min<std::size_t>(8,x.size()-i);
  const __mmask8 mask=static_cast<__mmask8>((1u<<n)-1);
  auto values=_mm512_maskz_loadu_pd(mask,x.data()+i);
  values=htmr_emr_svml_pow8_ha(values,_mm512_set1_pd(3.));
  _mm512_mask_storeu_pd(x.data()+i,mask,values);
 }
}
#endif
std::vector<double> stance_ramp(int n) {
 std::vector<double> x(n),cube(n);
 for(int i=0;i<n;++i)x[i]=cube[i]=double(i+1)/double(n+1);
#if defined(__linux__) && defined(__x86_64__)
 // NumPy DOUBLE_power_X86_V4 uses this original SVML high-accuracy kernel,
 // including masked tails. A scalar libm pow is not bitwise equivalent.
 if(__builtin_cpu_supports("avx512f")&&__builtin_cpu_supports("avx512dq")&&
    __builtin_cpu_supports("avx512bw")&&__builtin_cpu_supports("avx512vl"))numpy_cube(cube);
 else
#endif
 for(int i=0;i<n;++i)cube[i]=std::pow(x[i],3.);
 for(int i=0;i<n;++i)cube[i]*=(10.-15.*x[i])+6.*(x[i]*x[i]);
 return cube;
}
}

std::vector<std::vector<bool>> foot_contacts(const FootTrack&ankle,const FootTrack&toe,double fps,double percentile,double height_margin,double speed_threshold){
 if(ankle.empty()||toe.size()!=ankle.size()||percentile<0||percentile>100)throw std::invalid_argument("foot contact dimensions/percentile");const auto T=ankle.size(),F=ankle[0].size();std::vector<std::vector<bool>>out(T,std::vector<bool>(F));
 for(const auto*track:{&ankle,&toe}){std::vector<double>z;for(const auto&frame:*track){if(frame.size()!=F)throw std::invalid_argument("ragged foot track");for(const auto&p:frame)z.push_back(p[2]);}if(z.empty())throw std::invalid_argument("empty percentile input");std::sort(z.begin(),z.end());const double index=(z.size()-1)*(percentile/100.);auto lo=static_cast<std::size_t>(std::floor(index)),hi=static_cast<std::size_t>(std::ceil(index));double floor=z[lo]+(z[hi]-z[lo])*(index-lo);
 for(std::size_t f=0;f<F;++f){std::vector<double>d(T>0?T-1:0);for(std::size_t t=1;t<T;++t)d[t-1]=((*track)[t][f]-(*track)[t-1][f]).norm()*fps;for(std::size_t t=0;t<T;++t){double v=T==1?0.:(t==0?d[0]:(t==T-1?d.back():.5*(d[t]+d[t-1])));out[t][f]=out[t][f]||((*track)[t][f][2]<floor+height_margin&&v<speed_threshold);}}}return out;
}
Eigen::MatrixXd stance_targets(const Eigen::MatrixXd&xy,const std::vector<bool>&contact,int min_frames,int k,int m){
 if(xy.cols()!=2||xy.rows()!=static_cast<long>(contact.size())||k<0||m<0)throw std::invalid_argument("stance dimensions");const auto T=xy.rows();Eigen::MatrixXd offset=Eigen::MatrixXd::Zero(T,2);
 auto rk=stance_ramp(k),rm=stance_ramp(m);
 for(auto[au,bu]:contact_intervals(contact,min_frames)){const auto a=static_cast<long>(au),b=static_cast<long>(bu),len=b-a;// NumPy reduces the strided [time, xy] view in chronological order.
 // Eigen's columnwise mean uses a different vector/pairwise reduction.
 Eigen::RowVector2d anchor=Eigen::RowVector2d::Zero();for(long t=a;t<b;++t)for(int c=0;c<2;++c)anchor[c]+=xy(t,c);for(int c=0;c<2;++c)anchor[c]/=static_cast<double>(len);const auto start=std::max(a-k,0L),end=std::min(b+k,T);
 for(long t=start;t<a;++t)offset.row(t)+=rk[k-(a-start)+(t-start)]*(anchor-xy.row(a));
 for(long t=b;t<end;++t)offset.row(t)+=rk[k-1-(t-b)]*(anchor-xy.row(b-1));
 const auto n=std::min<long>(m,len);for(long t=a;t<b;++t){const auto j=t-a;const double in=j<n?1.-rm[j]:0.,out=j>=len-n?1.-rm[len-1-j]:0.;offset.row(t)+=(anchor-xy.row(t))+in*(xy.row(t)-xy.row(a))+out*(xy.row(t)-xy.row(b-1));}}
 return xy+offset;
}
}
