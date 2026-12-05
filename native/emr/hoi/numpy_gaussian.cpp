#include "numpy_gaussian.hpp"
#include "numpy_math.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <stdexcept>
namespace htmr::emr::hoi {
namespace {
void require(bool ok,const char*m){if(!ok)throw std::invalid_argument(m);}
double pairwise(const double*a,size_t n){
  if(n<8){double sum=-0.;for(size_t i=0;i<n;++i)sum+=a[i];return sum;}
  if(n<=128){std::array<double,8> r;std::copy(a,a+8,r.begin());size_t i=8;
    for(;i+8<=n;i+=8)for(size_t j=0;j<8;++j)r[j]+=a[i+j];
    double sum=((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));
    for(;i<n;++i)sum+=a[i];
    return sum;
  }
  const size_t half=(n/2)/8*8;return pairwise(a,half)+pairwise(a+half,n-half);
}
}
Eigen::MatrixXd numpy_gaussian_filter(const Eigen::MatrixXd&x,double sigma){
  if(x.rows()==0)return x;
  require(sigma>0 && sigma<250000,"HOI Gaussian sigma out of range");
  const int radius=static_cast<int>(4*sigma+.5);std::vector<double>w(2*radius+1);
  for(int k=-radius;k<=radius;++k)w[k+radius]=(-.5/(sigma*sigma))*(double(k)*double(k));
  numpy_exp_inplace(w);
  const double sum=pairwise(w.data(),w.size());for(auto&v:w)v/=sum;
  Eigen::MatrixXd y(x.rows(),x.cols());
  // scipy.ndimage's symmetric nearest-mode correlator: centre, far pairs to near.
  for(int t=0;t<x.rows();++t)for(int c=0;c<x.cols();++c){double v=x(t,c)*w[radius];
    for(int k=radius;k>=1;--k)v+=(x(std::max(t-k,0),c)+x(std::min<int>(t+k,x.rows()-1),c))*w[radius+k];
    y(t,c)=v;
  }
  return y;
}
}
