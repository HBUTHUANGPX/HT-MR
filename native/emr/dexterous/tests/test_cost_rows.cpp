#include "cost_rows.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
void require(bool ok,const char* msg) { if(!ok) throw std::runtime_error(msg); }
void near(double a,double b,double tol,const char* msg) {require(std::isfinite(a)&&std::abs(a-b)<=tol,msg);}
DexterousRowInput simple() {
  DexterousRowInput in;
  in.x=Eigen::VectorXd::Zero(8); in.x[3]=1;
  in.previous_q=in.prior_q=Eigen::VectorXd::Zero(7);
  in.prior_joint_weight=Eigen::VectorXd::Zero(1);
  DexterousRowLink l;
  l.linear=Eigen::MatrixXd::Zero(3,7); l.linear.leftCols(3).setIdentity();
  l.angular=Eigen::MatrixXd::Zero(3,7); l.angular.block<3,3>(0,3).setIdentity();
  in.links.push_back(l);
  DexterousRowPad p;
  p.point={.001,.002,.003}; p.normal={0,0,1}; p.anchor={.004,.006,.003};
  p.direction={0,1,0}; p.previous={0,.002,.003};
  p.rho=1.5; p.alpha=1; p.previous_valid=1;
  in.pads.push_back(p);
  return in;
}
int main() {try {
  auto in=simple(); DexterousRowConfig c;
  c.w_c=2;c.w_fix=3;c.lam=2;c.r_mm=4;
  auto rows=dexterous_cost_rows(in,c,.2);
  require(rows.main.size()==26,"all main rows retained including zero smooth/orient/prior");
  near(rows.main[0],-9,1e-14,"reach sign/mm/rho/weight");
  near(rows.main[1],-12,1e-14,"reach order");
  near(rows.main[4],-12,1e-14,"cone sqrt(lambda/2)");
  near(rows.main[6],4.5,1e-14,"local anti slip");
  near(rows.main_jacobian(0,0),1500,1e-12,"sliding tangent translation derivative");
  near(rows.main_jacobian(2,2),3000,1e-12,"normal translation derivative");
  near(rows.main_jacobian(6,0),-2250,1e-12,"slip derivative sign");
  auto cost=dexterous_card_costs(in,c,Eigen::VectorXd::Zero(0));
  near(cost.reach,225,1e-12,"CARD reach");near(cost.cone,288,1e-12,"CARD cone dot formula");
  near(cost.anti_slip,20.25,1e-12,"CARD anti slip");
  std::cout<<"cost rows formula tests passed\n";
  return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
