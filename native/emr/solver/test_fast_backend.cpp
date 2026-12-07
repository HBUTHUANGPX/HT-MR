#include "fast_backend.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>
namespace fb = htmr::emr::fast_backend;
void check(bool yes) { if (!yes) throw std::runtime_error("check failed"); }
void near(double a,double b,double tol=2e-7) {
 if (!std::isfinite(a) || std::abs(a-b)>tol*(1+std::abs(b))) {
  std::cerr << "got " << a << " want " << b << '\n'; throw std::runtime_error("numeric mismatch");
 }
}
void assembly() {
 const double J[]={1,2,3,4,5,6},d[]={2,-1,3},reg[]={.5,1.5};
 double P[4],c[2],error;
 fb::assemble(3,2,J,d,reg,.25,P,c,&error);
 near(error,14); near(P[0],18);near(P[1],32);near(P[2],32);near(P[3],82);
 near(c[0],-9);near(c[1],-21);
 fb::assemble(0,2,nullptr,nullptr,reg,1,P,c,&error);
 near(error,0);near(P[0],.5);near(P[1],0);near(P[2],0);near(P[3],1.5);near(c[0],0);near(c[1],0);
 fb::assemble(0,0,nullptr,nullptr,nullptr,0,nullptr,nullptr,&error);near(error,0);
 // A blocked-size rectangular Gram catches triangle/matrix-layout mistakes.
 const int r=149,n=37;std::vector<double> j(r*n),v(r),rr(n,.3),pp(n*n),cc(n);
 for(int k=0;k<r*n;++k)j[k]=std::sin(k*.71);
 for(int k=0;k<r;++k)v[k]=std::cos(k*.32);
 fb::assemble(r,n,j.data(),v.data(),rr.data(),.2,pp.data(),cc.data(),&error);
 long double e=0;for(double a:v)e+=(long double)a*a;near(error,e,1e-12);
 for(int col=0;col<n;++col){
  long double cv=0;for(int k=0;k<r;++k)cv-=(long double)j[k+r*col]*v[k];near(cc[col],cv,1e-12);
  for(int row=0;row<n;++row){long double p=0;for(int k=0;k<r;++k)p+=(long double)j[k+r*row]*j[k+r*col];
   if(row==col)p+=.3+.2*e;near(pp[row+n*col],p,1e-12);check(pp[row+n*col]==pp[col+n*row]);}
 }
}
void sequence(bool reuse,bool warm,bool ruiz) {
 fb::reset();fb::Settings s;s.reuse=reuse;s.ruiz=ruiz;s.eps_abs=1e-9;
 double x[2]={0,0},y[1]={0},z[1]={0};
 for(int i=0;i<30;++i){
  // Change every data block, including rows, penalty and an SPD off-diagonal.
  double P[]={2.+i*.1,.2,.2,3.+i*.1},c[]={-1.+i*.07,-5.+i*.13};
  double A[]={1.+i*.01,0},b[]={.1+i*.02},G[]={0,1.+i*.02},h[]={.3+i*.003},pen[]={i%2?.4:20.};
  const auto p0=std::array<double,4>{P[0],P[1],P[2],P[3]};
  const auto a0=std::array<double,2>{A[0],A[1]},g0=std::array<double,2>{G[0],G[1]};
  const double b0=b[0],h0=h[0],pen0=pen[0];
  auto result=fb::solve(2,1,1,P,c,A,b,G,h,pen,warm?x:nullptr,warm?y:nullptr,warm?z:nullptr,x,y,z,s);
  check(result.converged==1);check(result.iters>=0);
  const double ex=b[0]/A[0],u=-(c[1]+P[1]*ex)/P[3],bound=h[0]/G[1];
  const double ez=std::clamp(P[3]*(u-bound)/G[1],0.,pen[0]);
  const double ex1=u-G[1]*ez/P[3],ey=-(P[0]*ex+P[2]*ex1+c[0])/A[0];
  near(x[0],ex);near(x[1],ex1);near(y[0],ey);near(z[0],ez);
  check(std::equal(P,P+4,p0.begin()));check(std::equal(A,A+2,a0.begin()));check(std::equal(G,G+2,g0.begin()));
  check(b[0]==b0&&h[0]==h0&&pen[0]==pen0);
  if(i==9)s.ruiz_refresh_ratio=0.; if(i==19)s.ruiz_refresh_ratio=2.;
 }
}
void dimensions() {
 fb::Settings s;s.eps_abs=1e-9;
 for(int n:{1,5,2,7,1}){
  std::vector<double>P(n*n,0),c(n),x(n);
  for(int i=0;i<n;++i){P[i+n*i]=i+1;c[i]=-(i+1)*.25;}
  auto result=fb::solve(n,0,0,P.data(),c.data(),nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,x.data(),nullptr,nullptr,s);
  check(result.converged==1);for(double a:x)near(a,.25);
 }
 // Change only m/p while holding n fixed, including hard inequalities.
 double P[]={2,0,0,2},c[]={-2,-4},x[2],y[1],z[2],A[]={1,0},b[]={.3};
 double G[]={1,0,0,1},h[]={.1,.2},pen[]={INFINITY,INFINITY};
 auto a=fb::solve(2,0,2,P,c,nullptr,nullptr,G,h,pen,nullptr,nullptr,nullptr,x,nullptr,z,s);
 check(a.converged==1);near(x[0],.1);near(x[1],.2);near(z[0],1.8);near(z[1],3.6);
 auto bresult=fb::solve(2,1,0,P,c,A,b,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,x,y,nullptr,s);
 check(bresult.converged==1);near(x[0],.3);near(x[1],2);near(y[0],1.4);
 fb::reset();auto again=fb::solve(2,1,0,P,c,A,b,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,x,y,nullptr,s);
 check(again.converged==1);near(x[0],.3);near(x[1],2);
 s.max_iter=1; s.eps_abs=1e-7;s.ruiz=false;
 fb::solve(2,1,0,P,c,A,b,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,x,y,nullptr,s);
 s.max_iter=10000;s.ruiz=true;
 check(fb::solve(2,1,0,P,c,A,b,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,x,y,nullptr,s).converged==1);
}
void invalid() {
 double value=1,out=0;bool caught=false;
 try{fb::solve(0,0,0,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr);}catch(const std::invalid_argument&){caught=true;}check(caught);
 caught=false;try{fb::assemble(1,1,nullptr,&value,&value,0,&out,&out,&out);}catch(const std::invalid_argument&){caught=true;}check(caught);
 caught=false;fb::Settings s;s.ruiz_refresh_ratio=-1;
 try{fb::solve(1,0,0,&value,&value,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,nullptr,&out,nullptr,nullptr,s);}catch(const std::invalid_argument&){caught=true;}check(caught);
}
int main(){if(!__builtin_cpu_supports("avx2")||!__builtin_cpu_supports("fma"))return 77;assembly();for(bool r:{false,true})for(bool w:{false,true})for(bool z:{false,true})sequence(r,w,z);dimensions();invalid();
 std::thread a([]{sequence(true,false,true);}),b([]{dimensions();});a.join();b.join();
 std::cout<<"PASS assembly, 240 cold/incremental/warm QPs, dimension/settings changes, reset, input preservation, invalid inputs, thread isolation\n";
}
