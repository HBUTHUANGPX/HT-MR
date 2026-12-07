#include "common/runtime_library.hpp"
#include "trajectory_filter.hpp"
#include "filter_torch_profile.hpp"
#include "emr/human/poses.hpp"
#include "emr/human/scipy_math.hpp"
#include <cstdlib>
#include <dlfcn.h>
#include <cstdint>
#include <limits>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>
namespace htmr::emr::dexterous {
namespace {
using V3=Eigen::Vector3d;
using M3=Eigen::Matrix3d;
// Use the pinned SciPy LP64 GELSD runtime (not the NumPy ILP64 profile).
// Same private symbol scope as native/src/scipy_blas_runtime.cpp.
using Gelsd = void(*)(const int*,const int*,const int*,double*,const int*,double*,const int*,double*,const double*,int*,double*,const int*,int*,int*);
Gelsd scipy_gelsd(){
 static auto fn=[](){
  const auto path=htmr::runtime::library("emr-scipy","HTMR_EMR_SCIPY_BLAS_LIBRARY");
  void* h=dlopen(path.c_str(),RTLD_NOW|RTLD_LOCAL|RTLD_DEEPBIND);
  if(!h)throw std::runtime_error(dlerror());
  auto symbol=reinterpret_cast<Gelsd>(dlsym(h,"scipy_dgelsd_"));
  if(!symbol)throw std::runtime_error("pinned SciPy library has no scipy_dgelsd_");
  return symbol;
 }();return fn;
}
Eigen::MatrixXd gelsd(const Eigen::MatrixXd& input,const Eigen::MatrixXd& rhs,double rcond){
 if(input.rows()!=rhs.rows())throw std::invalid_argument("least-squares dimensions");
 int m=input.rows(),n=input.cols(),nrhs=rhs.cols(),lda=std::max(1,m),ldb=std::max(m,n),rank=0,info=0,lwork=-1;
 Eigen::MatrixXd a=input,b=Eigen::MatrixXd::Zero(ldb,nrhs);b.topRows(m)=rhs;Eigen::VectorXd singular(std::min(m,n));double query=0.;auto mn=std::min(m,n);std::vector<int> iw(std::max(1,mn*(14+3*int(std::ceil(std::log2(std::max(1,mn)))))));
 auto fn=scipy_gelsd();fn(&m,&n,&nrhs,a.data(),&lda,b.data(),&ldb,singular.data(),&rcond,&rank,&query,&lwork,iw.data(),&info);if(info)throw std::runtime_error("SciPy GELSD workspace query failed");lwork=std::max(1,static_cast<int>(query));std::vector<double> work(lwork);a=input;b.setZero();b.topRows(m)=rhs;info=0;fn(&m,&n,&nrhs,a.data(),&lda,b.data(),&ldb,singular.data(),&rcond,&rank,work.data(),&lwork,iw.data(),&info);if(info)throw std::runtime_error("SciPy GELSD failed");return b.topRows(n);
}
M3 rotvec_matrix(const V3&v){
 const double theta=htmr::emr::detail::scipy_norm3(v[0],v[1],v[2]);
 const double theta2=theta*theta;
 double scale;
 if(theta2<1e-12) scale=.5-theta2/48.+theta2*theta2/3840.;
 else scale=std::sin(theta*.5)/theta;
 const double x=scale*v[0],y=scale*v[1],z=scale*v[2],w=std::cos(theta*.5);
 const double x2=x*x,y2=y*y,z2=z*z,w2=w*w,xy=x*y,zw=z*w,xz=x*z,yw=y*w,yz=y*z,xw=x*w;
 M3 R;R<<x2-y2-z2+w2,2*(xy-zw),2*(xz+yw),2*(xy+zw),-x2+y2-z2+w2,2*(yz-xw),2*(xz-yw),2*(yz+xw),-x2-y2+z2+w2;return R;
}
V3 matrix_rotvec(const M3&R){
 Eigen::Vector4d q=htmr::emr::scipy_orthogonal_quaternion(R);
 if(q[0]<0.)q=-q;
 const double s=htmr::emr::detail::scipy_norm3(q[1],q[2],q[3]);
 // SciPy as_rotvec uses sin(angle/2), not the quaternion vector norm.
 // Although analytically equal, those denominators round differently.
 const double theta=2*std::atan2(s,q[0]);
 const double theta2=theta*theta;
 const double scale=theta<=1e-3 ? 2.+theta2/12.+7.*theta2*theta2/2880. : theta/std::sin(theta/2.);
 return q.tail<3>()*scale;
}
double einsum3(double a,double b,double c,double x,double y,double z){
 return htmr::emr::detail::numpy_einsum3(a,b,c,x,y,z);
}
M3 numpy_matmul(const M3&a,const M3&b){
 // These batched matrix einsums reduce j in 0,1,2 order, without FMA.
 // The batched matrix-vector reverse transform below instead pairs 0,2.
 M3 out;
 for(int i=0;i<3;++i)for(int k=0;k<3;++k)
  out(i,k)=(a(i,0)*b(0,k)+a(i,1)*b(1,k))+a(i,2)*b(2,k);
 return out;
}
M3 numpy_transpose_matmul(const M3&a,const M3&b){
 M3 out;
 for(int i=0;i<3;++i)for(int k=0;k<3;++k)
  out(i,k)=(a(0,i)*b(0,k)+a(1,i)*b(1,k))+a(2,i)*b(2,k);
 return out;
}
V3 numpy_matvec(const M3&a,const V3&v){
 return V3(einsum3(a(0,0),a(0,1),a(0,2),v[0],v[1],v[2]),
           einsum3(a(1,0),a(1,1),a(1,2),v[0],v[1],v[2]),
           einsum3(a(2,0),a(2,1),a(2,2),v[0],v[1],v[2]));
}
V3 numpy_transpose_matvec(const M3&a,const V3&v){
 // "tji,tj->ti" has a different strided reduction than "tij,tj->ti".
 V3 out;
 for(int i=0;i<3;++i)out[i]=(a(0,i)*v[0]+a(1,i)*v[1])+a(2,i)*v[2];
 return out;
}
V3 nearest(const V3&w,const V3&ref,TrajectoryArithmetic arithmetic){
 const double t2=(w[0]*w[0]+w[1]*w[1])+w[2]*w[2];if(t2<1e-6)return w;
 double t;
 if(arithmetic==TrajectoryArithmetic::Torch){
#ifdef HTMR_FILTER_TORCH_PROFILE
  t=detail::torch_scalar_sqrt(t2);
#else
  throw std::runtime_error("Torch trajectory arithmetic requires the pinned filter runtime");
#endif
 }else t=std::sqrt(t2);
 const V3 u=w/t;const double k=std::nearbyint((u.dot(ref)-t)/(2*std::numbers::pi));return u*(t+2*std::numbers::pi*k);
}
Eigen::MatrixXd fit_coefficients(const Eigen::MatrixXd& y,int order){
 const Eigen::Index n=y.rows();
 // scipy.signal._polyutils.polyfit scales each descending Vandermonde column by its L2 norm.
 Eigen::MatrixXd descending(n,order+1);Eigen::VectorXd scale(order+1);
 for(int col=0;col<=order;++col){int power=order-col;double norm2=0.;for(Eigen::Index i=0;i<n;++i){descending(i,col)=std::pow(static_cast<double>(i),power);norm2+=descending(i,col)*descending(i,col);}scale[col]=std::sqrt(norm2);descending.col(col)/=scale[col];}
 Eigen::MatrixXd coeff=gelsd(descending,y,n*std::numeric_limits<double>::epsilon());for(int j=0;j<=order;++j)coeff.row(j)/=scale[j];return coeff;
}
Eigen::VectorXd savgol_coefficients(int window,int order){
 const int half=window/2,rem=window%2;const double pos=rem?static_cast<double>(half):static_cast<double>(half)-.5;Eigen::MatrixXd A(order+1,window);
 // SciPy uses conv ordering: flip the sample coordinates, then solve A*coeff=e0 in minimum norm.
 for(int col=0;col<window;++col){double x=window-1-pos-col,power=1.;for(int row=0;row<=order;++row){A(row,col)=power;power*=x;}}
 Eigen::VectorXd rhs=Eigen::VectorXd::Zero(order+1);rhs[0]=1.;return gelsd(A,rhs,std::numeric_limits<double>::epsilon());
}
int padded_index(int i,int n,SavgolMode mode,bool&constant){
 constant=false;if(i>=0&&i<n)return i;
 switch(mode){
 case SavgolMode::Interp:case SavgolMode::Constant:constant=true;return 0;
 case SavgolMode::Nearest:return i<0?0:n-1;
 case SavgolMode::Wrap:{int r=i%n;return r<0?r+n:r;}
 case SavgolMode::Mirror:
  if(n==1)return 0;
  while(i<0||i>=n){if(i<0)i=-i;else i=2*n-2-i;}return i;
 }
 constant=true;return 0;
}
void rotate_chart(Eigen::MatrixXd&q,const MovingFrame&frame,bool to_object){
 const Eigen::Index T=q.rows();
 for(Eigen::Index t=0;t<T;++t){M3 R;for(int i=0;i<3;++i)for(int j=0;j<3;++j)R(i,j)=frame.rotation(t,i*3+j);V3 p=frame.translation.row(t).transpose();
  if(to_object){q.block<1,3>(t,0)=numpy_transpose_matvec(R,q.block<1,3>(t,0).transpose()-p).transpose();const M3 Rw=rotvec_matrix(q.block<1,3>(t,3).transpose());q.block<1,3>(t,3)=matrix_rotvec(numpy_transpose_matmul(R,Rw)).transpose();}
  else{const M3 Rf=rotvec_matrix(q.block<1,3>(t,3).transpose());q.block<1,3>(t,0)=(numpy_matvec(R,q.block<1,3>(t,0).transpose())+p).transpose();q.block<1,3>(t,3)=matrix_rotvec(numpy_matmul(R,Rf)).transpose();}
 }
}
void continuous(Eigen::MatrixXd&q,TrajectoryArithmetic arithmetic){for(Eigen::Index t=1;t<q.rows();++t){V3 current=q.block<1,3>(t,3).transpose(),previous=q.block<1,3>(t-1,3).transpose();q.block<1,3>(t,3)=nearest(current,previous,arithmetic).transpose();}}
}
SavgolMode savgol_mode(const std::string&mode){if(mode=="interp")return SavgolMode::Interp;if(mode=="mirror")return SavgolMode::Mirror;if(mode=="nearest")return SavgolMode::Nearest;if(mode=="constant")return SavgolMode::Constant;if(mode=="wrap")return SavgolMode::Wrap;throw std::invalid_argument("mode must be 'mirror', 'constant', 'nearest', 'interp' or 'wrap'");}
Eigen::MatrixXd savgol_filter(const Eigen::Ref<const Eigen::MatrixXd>&input,int window,int order,SavgolMode mode,double cval){
 if(window<1)throw std::invalid_argument("window_length must be a positive integer");if(order<0||order>=window)throw std::invalid_argument("polyorder must be less than window_length");
 const Eigen::Index T=input.rows();if(mode==SavgolMode::Interp&&window>T)throw std::invalid_argument("If mode is 'interp', window_length must be less than or equal to the size of x");
 if(T==0)return input;
 auto coeff=savgol_coefficients(window,order);Eigen::MatrixXd out(T,input.cols());const int half=window/2;
 // Match ndimage's correlate1d reduction, including its epsilon-based symmetry
 // branch. Even kernels start with the last term before traversing the rest.
 int symmetric=0;
 if(window%2){symmetric=1;for(int i=1;i<=half;++i)if(std::abs(coeff[half+i]-coeff[half-i])>std::numeric_limits<double>::epsilon()){symmetric=0;break;}
  if(!symmetric){symmetric=-1;for(int i=1;i<=half;++i)if(std::abs(coeff[half+i]+coeff[half-i])>std::numeric_limits<double>::epsilon()){symmetric=0;break;}}}
 for(Eigen::Index t=0;t<T;++t)for(Eigen::Index c=0;c<input.cols();++c){
  auto sample=[&](int k){bool constant=false;int idx=padded_index(static_cast<int>(t)+k-half+(window%2==0),static_cast<int>(T),mode,constant);return constant?(mode==SavgolMode::Constant?cval:0.):input(idx,c);};
  double sum;
  if(symmetric){sum=sample(half)*coeff[half];for(int k=0;k<half;++k)sum+=(symmetric>0?sample(k)+sample(window-1-k):sample(k)-sample(window-1-k))*coeff[window-1-k];}
  else {sum=sample(window-1)*coeff[0];for(int k=0;k<window-1;++k)sum+=sample(k)*coeff[window-1-k];}
  out(t,c)=sum;
 }
 if(mode==SavgolMode::Interp){
  auto left=fit_coefficients(input.topRows(window),order),right=fit_coefficients(input.bottomRows(window),order);
  for(int side=0;side<2;++side)for(int j=0;j<half;++j)for(Eigen::Index c=0;c<input.cols();++c){int t=side?int(T)-half+j:j;double x=side?window-half+j:j;const auto&coeff=side?right:left;double value=0.;for(int k=0;k<=order;++k)value=value*x+coeff(k,c);out(t,c)=value;}

 }
 return out;
}
Eigen::MatrixXd savgol_trajectory(const Eigen::Ref<const Eigen::MatrixXd>&input,int window,int order,SavgolMode mode,const MovingFrame*frame){
 return savgol_trajectory(input,window,order,mode,frame,TrajectoryArithmetic::Standalone);
}
Eigen::MatrixXd savgol_trajectory(const Eigen::Ref<const Eigen::MatrixXd>&input,int window,int order,SavgolMode mode,const MovingFrame*frame,TrajectoryArithmetic arithmetic){
 if(input.cols()<6)throw std::invalid_argument("trajectory requires translation and axis-angle columns");const Eigen::Index T=input.rows();if(frame&&(frame->rotation.rows()!=T||frame->rotation.cols()!=9||frame->translation.rows()!=T||frame->translation.cols()!=3))throw std::invalid_argument("moving frame dimensions must be T×3×3 and T×3");
 Eigen::MatrixXd q=input;
 if(frame)rotate_chart(q,*frame,true);
 continuous(q,arithmetic);
 int win=std::min<int>(window,(T%2)?static_cast<int>(T):static_cast<int>(T)-1);
 if(win>order)q=savgol_filter(q,win,order,mode);
 if(frame){rotate_chart(q,*frame,false);continuous(q,arithmetic);}
 return q;
}
}
