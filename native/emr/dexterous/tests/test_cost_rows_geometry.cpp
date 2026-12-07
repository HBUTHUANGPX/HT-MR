#include "cost_rows.hpp"
#include <iostream>
#include <stdexcept>
#include <cmath>
using namespace htmr::emr;
void check(bool b) {if(!b)throw std::runtime_error("collision/hard row formula mismatch");}
void near(double a,double b) {check(std::isfinite(a)&&std::abs(a-b)<1e-9);}
int main(){try{
  DexterousRowInput in;
  in.x=Eigen::VectorXd::Zero(7);in.x[3]=1;
  in.previous_q=in.prior_q=Eigen::VectorXd::Zero(6);in.prior_joint_weight.resize(0);
  DexterousRowLink l;l.linear=Eigen::MatrixXd::Zero(3,6);l.angular=l.linear;
  in.links.push_back(l); l.linear(0,0)=1;in.links.push_back(l);
  in.capsules={{0,{0,0,0},{0,0,.01},.002},{1,{.003,0,0},{.003,0,.01},.002},
               {1,{.03,0,0},{.03,0,.01},.002}};
  in.self_pairs={{0,1},{0,2}};in.finger_pairs=1;
  in.other_hand=std::vector<DexterousOtherCapsule>{{{.006,0,0},{.006,0,.01},.002}};
  in.has_object=1;
  in.object={{1,{-.002,0,0},{1,0,0},0,1},{1,{.002,0,0},{1,0,0},0,1},
             {1,{-.004,0,0},{1,0,0},0,0},{1,{-.001,0,0},{1,0,0},0,1}};
  in.palm={{1,{.003,0,0},{1,0,0},.001,.0005}};
  DexterousRowConfig c;c.w_self=2;c.m_mm=2;c.w_hh=3;c.hh_m_mm=1;
  c.w_obj=4;c.eps_mm=1;c.delta_max_mm=5;
  auto r=dexterous_cost_rows(in,c,.25);
  check(r.main.size()==16&&r.object.size()==4&&r.hard.size()==5);
  near(r.main[6],6);near(r.main_jacobian(6,0),-2000);
  near(r.main[8],6);near(r.main_jacobian(8,0),3000);
  near(r.object[0],4);near(r.object_jacobian(0,0),-4000);
  near(r.object[1],0);near(r.object_jacobian(1,0),0);
  near(r.object[2],0);near(r.hard[2],100);near(r.hard_jacobian(2,0),0);
  near(r.object[3],0);near(r.object_jacobian(3,0),0); // strict hinge tie
  near(r.hard[0],2.75);near(r.hard_jacobian(0,0),1000);
  near(r.hard[4],1.25);near(r.hard_jacobian(4,0),1000);
  Eigen::Vector3d all;all<<2,0,4;
  auto cc=dexterous_card_costs(in,c,all);
  near(cc.collision_self,36);near(cc.collision_object,160); // ALL samples, not chosen valid rows
  // Equal gap but opposite derivatives: reference argmin takes the first pair.
  in.capsules[2].p0={-.003,0,0};in.capsules[2].p1={-.003,0,.01};
  r=dexterous_cost_rows(in,c,.25);near(r.main_jacobian(6,0),-2000);
  std::swap(in.self_pairs[0],in.self_pairs[1]);
  r=dexterous_cost_rows(in,c,.25);near(r.main_jacobian(6,0),2000);
  in.has_object=0;in.has_previous=0;
  r=dexterous_cost_rows(in,c,.25);
  check(r.object.isZero()&&r.object_jacobian.isZero());near(r.hard[0],4.75);
  in.finger_pairs=3;bool rejected=false;
  try { (void)dexterous_cost_rows(in,c,.25); } catch(const std::invalid_argument&) {rejected=true;}
  check(rejected); // cannot silently reinterpret nonuniform pair groups
  std::cout<<"collision/hard rows formula tests passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
