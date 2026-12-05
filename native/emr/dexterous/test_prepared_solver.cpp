#include "prepared_solver.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
using Vec=Eigen::VectorXd;
using Mat=Eigen::MatrixXd;
void check(bool b,const char* msg){if(!b)throw std::runtime_error(msg);}
void near(double a,double b,double eps,const char* msg){check(std::isfinite(a)&&std::abs(a-b)<=eps,msg);}
DexterousPreparedState geometry(const Vec& x) {
  DexterousPreparedState s;auto& a=s.rows;a.x=x;
  a.previous_q=a.prior_q=Vec::Zero(7);a.prior_joint_weight=Vec::Zero(1);a.has_previous=1;
  DexterousRowLink l;l.position=x.head<3>();l.origin=l.position;
  l.rotation=Eigen::Quaterniond(x[3],x[4],x[5],x[6]).toRotationMatrix();
  l.linear=Mat::Zero(3,7);l.linear.leftCols(3).setIdentity();l.angular=Mat::Zero(3,7);l.angular.block<3,3>(0,3)=l.rotation;
  a.links.push_back(l);a.tips.push_back({0,{0,0,0},{0,0,1},{0,0,0},{0,0,1},1});
  a.object.push_back({0,{0,0,0},{1,0,0},1,0});
  a.palm.push_back({0,{.1,0,0},{1,0,0},0,0});
  s.selected=Eigen::VectorXi(0);s.all_depths_mm=Vec::Zero(3);return s;
}
int main(){try{
  Vec x=Vec::Zero(8);x[3]=1;x[0]=.025;x[1]=-.02;x[2]=.01;x[7]=.25;
  DexterousPreparedOptions o;o.cost.w_tip=.01;o.cost.w_theta=2;o.cost.w_omega=1;o.cost.m_mm=1;o.cost.delta_max_mm=3;o.cost.w_obj=4;o.cost.eps_mm=1;o.stop_relative=0;o.qp.eps_abs=1e-8;
  DexterousPreparedBounds b{Vec::Constant(7,-.3),Vec::Constant(7,.3)};
  auto prepared=geometry(x);auto rows=dexterous_cost_rows(prepared.rows,o.cost,o.margin_mm);
  prepared.all_depths_mm<<0,2,5;
  auto e=dexterous_prepared_merit(prepared,rows,o);
  near(e.internal_cost,.1125+.25+272,1e-12,"full-depth merit must include samples absent from selected rows");
  near(e.violation,2,1e-12,"un-tightened true penetration violation");
  near(e.merit,e.internal_cost+2e9,1e-6,"true merit penalty");
  auto d=dexterous_assemble_qp(rows,x,b,e.internal_cost,o);
  check(d.Q.rows()==7&&d.G.rows()==2,"QP assembly dimensions");
  near(d.Q(0,0),.01+o.regularization+o.damping*o.cost_scale*e.internal_cost,1e-15,"GN no factor two and cost damping");
  near(d.c[0],.00025,1e-15,"linear cost sign/scale");near(d.G(1,0),0,1e-12,"relative palm motion cancels");
  near(d.upper[0],.275,1e-15,"translation upper step");near(d.lower[6],-.55,1e-15,"joint x/card index mapping");
  near(d.upper[3],1000,0,"rotation is unbounded before trust intersection");
  auto c=dexterous_prepared_converge_options(7,2,o);
  check(c.penalty.size()==16&&c.trust_scale.size()==7,"controller options dimensions");
  near(c.penalty[0],1e5,1e-10,"scaled hard penalty");near(c.penalty[2],1e8,1e-7,"bound penalty 1000x");
  Vec previous=Vec::Zero(7);previous[6]=.5;
  auto box=dexterous_prepared_bounds(Vec::Constant(1,-.3),Vec::Constant(1,.3),previous,true,.01,.1);
  check(box.lower.size()==7,"frame feasible bounds dimensions");near(box.lower[6],.4,1e-15,"inverted joint bound clamps high to low");near(box.upper[6],.4,1e-15,"inverted joint bound high");
  auto box2=dexterous_prepared_bounds(Vec::Constant(1,-.3),Vec::Constant(1,.3),previous,false,.01,.1,2.,.02);
  near(box2.upper[0],1000,0,"first-frame no velocity caps");
  Vec v=Vec::Zero(7);v[0]=1;v[6]=-2;v[4]=.2;
  x.segment<4>(3)<<std::cos(.3),std::sin(.3),0,0;
  auto y=dexterous_retract_project(x,v,b);
  check(y.size()==8,"retraction dimensions");near(y[0],.3,0,"project translation");near(y[7],-.3,0,"project joints");
  near(y[6],std::sin(.3)*std::sin(.1),1e-15,"quaternion RIGHT multiply");near(y.segment<4>(3).norm(),1,1e-15,"quaternion renormalization");
  b.lower.segment<3>(3).setZero();b.upper.segment<3>(3).setZero();
  auto y2=dexterous_retract_project(x,v,b);check(y2.segment<4>(3)==y.segment<4>(3),"project must not clip quaternion/chart rotation");
  x.segment<4>(3)<<1,0,0,0;
  int calls=0;DexterousPreparedSolver solver([&](const Vec& z){++calls;return geometry(z);},b,o);
  auto init=solver.evaluate(x);auto cheap=solver.evaluate(x,0.);
  near(cheap.merit,init.internal_cost,1e-15,"lazy lower bound");near(cheap.internal_cost,0,0,"lazy placeholder aux");
  auto solved=solver.solve(x,40);
  check(solved.x.size()==8&&solved.accepted>0,"native controller must run actual QPs");
  check(solved.x.head<3>().norm()<1e-5&&std::abs(solved.x[7])<1e-5,"prepared solve reaches target");
  check(solved.evaluation.merit<init.merit&&solved.warm.x.size()==7,"real accepted state/warm propagation");
  check(calls>=solved.accepted+1,"accepted configurations must use fresh geometry");
  std::cout<<"prepared solver formula/integration passed; iterations="<<solved.iterations<<" accepted="<<solved.accepted<<" merit="<<solved.evaluation.merit<<'\n';
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
