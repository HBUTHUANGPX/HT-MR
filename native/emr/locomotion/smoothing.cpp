#include "smoothing.hpp"
#include <cmath>
#include <vector>
#include <algorithm>
#include <stdexcept>
namespace htmr::emr {
namespace {
Eigen::MatrixXd gaussian(const Eigen::MatrixXd&x,double sigma){
 const int radius=static_cast<int>(4.*sigma+.5);std::vector<double>w(2*radius+1);double sum=0.;for(int i=-radius;i<=radius;++i){w[i+radius]=std::exp(-.5/(sigma*sigma)*double(i*i));sum+=w[i+radius];}for(auto&v:w)v/=sum;
 Eigen::MatrixXd y(x.rows(),x.cols());for(int t=0;t<x.rows();++t)for(int c=0;c<x.cols();++c){double value=x(t,c)*w[radius];for(int i=radius;i>=1;--i){
 const double pair=x(std::max(t-i,0),c)+x(std::min<int>(t+i,x.rows()-1),c);
#if defined(__linux__) && defined(__x86_64__)
 // SciPy 1.18.1 Linux ndimage correlator: separate product and addition.
 value+=pair*w[radius+i];
#else
 value=std::fma(pair,w[radius+i],value);
#endif
 }y(t,c)=value;}return y;
}
}
Eigen::MatrixXd smooth_poses(const Eigen::MatrixXd&input,double dt,double sigma_pos,double sigma_rot){
 if(input.cols()%7||dt<=0)throw std::invalid_argument("pose columns/dt");Eigen::MatrixXd out=input;
 for(int j=0;j<input.cols();j+=7){if(sigma_pos>0)out.middleCols(j,3)=gaussian(input.middleCols(j,3),sigma_pos/dt);
 if(sigma_rot>0){Eigen::MatrixXd q=input.middleCols(j+3,4);double sign=1.;for(int t=1;t<input.rows();++t){if(input.row(t).segment(j+3,4).dot(input.row(t-1).segment(j+3,4))<0)sign*=-1.;q.row(t)*=sign;}q=gaussian(q,sigma_rot/dt);for(int t=0;t<q.rows();++t)q.row(t)/=q.row(t).norm();out.middleCols(j+3,4)=q;}}
 return out;
}
}
