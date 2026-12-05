#pragma once
#include "hand_sequence.hpp"
#include <istream>
#include <stdexcept>
namespace htmr::emr::hand_io {
template<class T>void read(std::istream& f,T& v){if(!(f>>v))throw std::runtime_error("hand replay: truncated input");}
template<class D>void values(std::istream& f,Eigen::MatrixBase<D>& v){for(int i=0;i<v.rows();++i)for(int j=0;j<v.cols();++j)read(f,v(i,j));}
inline DexterousHandSequenceOptions header(std::istream& f,int& frames){
 int magic;read(f,magic);read(f,frames);if(magic!=670044||frames<1||frames>1000000)throw std::runtime_error("hand replay: header");
 DexterousHandSequenceOptions o;auto& s=o.solve;auto& c=s.cost;
 for(double* p:{&c.w_c,&c.w_fix,&c.lam,&c.r_mm,&c.w_tip,&c.w_n,&c.w_b,&c.w_t,&c.w_omega,&c.w_theta,&c.w_self,&c.m_mm,&c.w_hh,&c.hh_m_mm,&c.w_orient,&c.w_obj,&c.eps_mm,&c.delta_max_mm})read(f,*p);
 for(double* p:{&s.margin_mm,&s.cost_scale,&s.regularization,&s.damping,&s.penalty,&s.penalty_true,&s.trust_translation,&s.trust_rotation,&s.trust_joint,&s.radius,&s.shrink,&s.minimum_radius,&s.tolerance,&s.stop_relative,&s.qp.eps_abs})read(f,*p);
 int lazy;read(f,lazy);s.lazy_merit=lazy;
 for(double* p:{&o.translation_cap,&o.joint_cap,&o.warm_start_previous,&o.prior_wt,&o.free_wt,&o.free_wr,&o.free_wj,&o.contact_wt,&o.contact_wr,&o.contact_wj,&o.smooth_follow})read(f,*p);
 read(f,o.max_iterations);read(f,o.free_iterations);return o;
}
inline DexterousHandFrameInput frame(std::istream& f,const DexterousHandGeometry& g){
 DexterousHandFrameInput in;int nv=6+g.joint_names.size();in.initial_q.resize(nv);in.previous_initial_q.resize(nv);in.contact_joint_weight.resize(nv-6);
 values(f,in.initial_q);values(f,in.previous_initial_q);values(f,in.contact_joint_weight);read(f,in.free_weight);read(f,in.prior_scale);int cap;read(f,cap);if(cap){double t;read(f,t);in.translation_cap=t;}
 in.frame=load_dexterous_hand_frame(f,g);return in;
}
}
