#include "prepared_solver.hpp"
#include "cost_rows_fixture.hpp"
#include <fstream>
#include <iostream>
#include <cmath>
using namespace htmr::emr;
using namespace htmr::emr::cost_rows_test;
namespace {
size_t checked=0;double max_error=0;
void equal(const Mat& a,const Mat& b,const char* name){
 check(a.rows()==b.rows()&&a.cols()==b.cols(),std::string(name)+" dimensions");
 for(int i=0;i<a.rows();++i)for(int j=0;j<a.cols();++j){double d=std::abs(a(i,j)-b(i,j));max_error=std::max(max_error,d);++checked;
  check(std::isfinite(a(i,j))&&d<=2e-9+1e-12*std::abs(b(i,j)),std::string(name)+" original mismatch at "+std::to_string(i)+","+std::to_string(j));}
}
}
int main(int argc,char** argv){try{
 check(argc==3,"usage: prepared-reference rows-fixture prepared-fixture");std::ifstream rf(argv[1]),pf(argv[2]);int magic,n,magic2,n2;read(rf,magic);read(rf,n);read(pf,magic2);read(pf,n2);check(magic==670041&&magic2==670042&&n==n2,"fixture header");
 for(int i=0;i<n;++i){auto a=load(rf);DexterousPreparedOptions o;o.cost=a.cfg;o.margin_mm=a.margin;o.cost_scale=.0007;o.regularization=.0003;o.damping=.00002;o.penalty_true=1234567.;
  double steps,cap;read(pf,steps);read(pf,cap);auto lo=vector(pf),hi=vector(pf),v=vector(pf),xn=vector(pf);Vec expected(4);values(pf,expected);
  auto Q=matrix(pf);auto c=vector(pf);auto G=matrix(pf);auto h=vector(pf),up=vector(pf),low=vector(pf);
  Vec jl(3),ju(3);jl<<-.5,-.4,-.3;ju<<.7,.6,.5;
  auto bounds=dexterous_prepared_bounds(jl,ju,a.in.previous_q,a.in.has_previous>0,.012,.15,steps,cap<0?std::nullopt:std::optional<double>(cap));
  equal(bounds.lower,lo,"lower feasible");equal(bounds.upper,hi,"upper feasible");
  auto state=DexterousPreparedState{a.in,Eigen::VectorXi::Zero(a.in.pads.size()),a.depths};
  auto rows=dexterous_cost_rows(a.in,a.cfg,a.margin);auto ev=dexterous_prepared_merit(state,rows,o);Vec e(4);e<<ev.merit,ev.internal_cost,ev.total,ev.violation;equal(e,expected,"merit");
  auto d=dexterous_assemble_qp(rows,a.in.x,bounds,ev.internal_cost,o);
  equal(d.Q,Q,"Q");equal(d.c,c,"c");equal(d.G,G,"G");equal(d.h,h,"h");equal(d.upper,up,"upper step");equal(d.lower,low,"lower step");equal(dexterous_retract_project(a.in.x,v,bounds),xn,"retract/project");
  // The native controller adapter must use the same real assembly, not callback QPs.
  DexterousPreparedSolver solver([state](const Vec& x){check((x.array()==state.rows.x.array()).all(),"unexpected geometry query");return state;},bounds,o);
  auto evaluated=solver.evaluate(a.in.x);auto linear=solver.linearize(a.in.x,evaluated);
  equal(linear.Q,Q,"adapter Q");equal(linear.c,c,"adapter c");
 }
 std::cout<<n<<" original prepared cases; values="<<checked<<" max_abs="<<max_error<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
