#pragma once
// Test-only reader for the frozen pinned-source fixture.
#include "cost_rows.hpp"
#include <istream>
#include <stdexcept>
#include <string>
namespace htmr::emr::cost_rows_test {
using Vec=Eigen::VectorXd;using Mat=Eigen::MatrixXd;
inline void check(bool ok,const std::string& s){if(!ok)throw std::runtime_error(s);}
template<class T> void read(std::istream& f,T& x){f>>x;check(bool(f),"truncated/invalid fixture");}
template<class D> void values(std::istream& f,Eigen::MatrixBase<D>& x){
  for(int i=0;i<x.rows();++i)for(int j=0;j<x.cols();++j)read(f,x(i,j));
}
inline Vec vector(std::istream& f){int n;read(f,n);check(n>=0&&n<10000,"fixture vector dimension");Vec x(n);values(f,x);return x;}
inline Mat matrix(std::istream& f){int r,c;read(f,r);read(f,c);check(r>=0&&r<10000&&c>=0&&c<1000,"fixture matrix dimension");Mat x(r,c);values(f,x);return x;}
struct Case {DexterousRowInput in;DexterousRowConfig cfg;double margin;bool fd;Vec depths,cost;DexterousCostRows expected;};
inline Case load(std::istream& f) {
  Case a;int nv,L,F,T,B,C,G,Pairs,H,K,CP,N,follow,fd;
  for(auto p:{&nv,&L,&F,&T,&B,&C,&G,&Pairs,&H,&K,&CP,&N,&follow,&fd})read(f,*p);
  a.fd=fd;read(f,a.margin);auto& c=a.cfg;auto& in=a.in;
  for(double* p:{&c.w_c,&c.w_fix,&c.lam,&c.r_mm,&c.w_tip,&c.w_n,&c.w_b,&c.w_t,&c.w_omega,&c.w_theta,
       &c.w_self,&c.m_mm,&c.w_hh,&c.hh_m_mm,&c.w_orient,&c.w_obj,&c.eps_mm,&c.delta_max_mm})read(f,*p);
  for(double* p:{&in.has_previous,&in.has_object,&in.prior_translation_weight,&in.prior_rotation_weight})read(f,*p);
  in.x.resize(nv+1);in.previous_q.resize(nv);in.prior_q.resize(nv);in.prior_joint_weight.resize(nv-6);
  values(f,in.x);values(f,in.previous_q);values(f,in.prior_q);values(f,in.prior_joint_weight);
  if(follow){in.reference_step=Vec(nv);values(f,*in.reference_step);}
  in.links.resize(L);
  for(auto& l:in.links){values(f,l.rotation);values(f,l.position);values(f,l.origin);l.linear.resize(3,nv);l.angular.resize(3,nv);values(f,l.linear);values(f,l.angular);}
  in.pads.resize(F);
  for(auto& p:in.pads){read(f,p.link);values(f,p.point);values(f,p.normal);values(f,p.anchor);values(f,p.direction);values(f,p.previous);values(f,p.palmar);values(f,p.shape);
    for(double* v:{&p.alpha,&p.rho,&p.active,&p.previous_valid,&p.orient_gate})read(f,*v);}
  in.tips.resize(T);
  for(auto& t:in.tips){read(f,t.link);values(f,t.apex);values(f,t.belly);values(f,t.target_apex);values(f,t.target_normal);read(f,t.weight);}
  in.bones.resize(B);
  for(auto& b:in.bones){read(f,b.link);values(f,b.axis);values(f,b.target);read(f,b.weight);}
  in.capsules.resize(C);
  for(auto& c0:in.capsules){read(f,c0.link);values(f,c0.p0);values(f,c0.p1);read(f,c0.radius);}
  in.finger_pairs=G;in.self_pairs.resize(Pairs);for(auto& p:in.self_pairs)values(f,p);
  if(H>=0){in.other_hand=std::vector<DexterousOtherCapsule>(H);for(auto& c0:*in.other_hand){values(f,c0.p0);values(f,c0.p1);read(f,c0.radius);}}
  in.object.resize(K);
  for(auto& o:in.object){read(f,o.link);values(f,o.point);values(f,o.normal);read(f,o.offset);read(f,o.valid);}
  read(f,in.palm_link);in.palm.resize(CP);
  for(auto& p:in.palm){read(f,p.link);values(f,p.point);values(f,p.normal);read(f,p.plane_offset);read(f,p.cover_radius);}
  a.depths.resize(N);values(f,a.depths);
  a.expected.main=vector(f);a.expected.object=vector(f);a.expected.hard=vector(f);
  a.expected.main_jacobian=matrix(f);a.expected.object_jacobian=matrix(f);a.expected.hard_jacobian=matrix(f);
  a.cost.resize(10);values(f,a.cost);return a;
}
}
