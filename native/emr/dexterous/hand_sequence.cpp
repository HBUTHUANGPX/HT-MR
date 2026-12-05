#include "hand_sequence.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
namespace htmr::emr {
namespace {
using Vec=Eigen::VectorXd;using V3=Eigen::Vector3d;
void need(bool b,const char* s){if(!b)throw std::invalid_argument(s);}
double even(double x){double f=std::floor(x),d=x-f;return d<.5?f:d>.5?f+1:std::fmod(f,2.)==0?f:f+1;}
V3 nearest(const V3& w,const V3& ref){
#ifdef HTMR_EMR_HAND_COMPILED_CHART
 // The compiled sequence fuses the norm, reference dot and chart lift.
 const double t2=std::fma(w[2],w[2],std::fma(w[0],w[0],w[1]*w[1]));
 if(t2<1e-6)return w;
 const double t=std::sqrt(t2);const V3 u=w/t;
 const double dot=std::fma(u[2],ref[2],std::fma(u[1],ref[1],u[0]*ref[0]));
 const double k=even((dot-t)/(2*std::numbers::pi));
 return u*std::fma(2*std::numbers::pi,k,t);
#else
 double t2=w.dot(w);if(t2<1e-6)return w;double t=std::sqrt(t2);V3 u=w/t;double k=even((u.dot(ref)-t)/(2*std::numbers::pi));return u*(t+2*std::numbers::pi*k);
#endif
}
}
Vec dexterous_card_to_x(const Vec& q){
 return dexterous_card_to_x(q,RowExecutionContext::Materialized);
}
Vec dexterous_card_to_x(const Vec& q,RowExecutionContext context){
 need(q.size()>=6&&q.allFinite(),"hand sequence: invalid CARD pose");Vec x(q.size()+1);x.head<3>()=q.head<3>();x.tail(q.size()-6)=q.tail(q.size()-6);
 const bool compiled=context==RowExecutionContext::CompiledSolver||context==RowExecutionContext::CompiledSequence;
 const V3 w=q.segment<3>(3);const double t2=compiled?std::fma(w[2],w[2],std::fma(w[0],w[0],w[1]*w[1])):w.dot(w);const bool small=t2<1e-12;const double t=std::sqrt(small?1.:t2);
 x[3]=small?(compiled?std::fma(-.125,t2,1.):1.-t2/8.):std::cos(.5*t);
 x.segment<3>(4)=(small?(compiled?std::fma(-1./48.,t2,.5):.5-t2/48.):std::sin(.5*t)/t)*w;return x;
}
Vec dexterous_x_to_card(const Vec& x){
 return dexterous_x_to_card(x,RowExecutionContext::Materialized);
}
Vec dexterous_x_to_card(const Vec& x,RowExecutionContext context){
 need(x.size()>=7&&x.allFinite()&&x.segment<4>(3).squaredNorm()>0,"hand sequence: invalid quaternion pose");
 const bool compiled=context==RowExecutionContext::CompiledSolver||context==RowExecutionContext::CompiledSequence;
 Eigen::Vector4d q=x.segment<4>(3);
 const double norm=compiled?std::sqrt(std::fma(q[3],q[3],std::fma(q[2],q[2],std::fma(q[0],q[0],q[1]*q[1])))):q.norm();
 q/=norm;if(q[0]<0)q=-q;
 const V3 v=q.tail<3>();double s2=compiled?std::fma(v[2],v[2],std::fma(v[0],v[0],v[1]*v[1])):v.dot(v);const bool small=s2<1e-16;const double s=std::sqrt(small?1.:s2);const double scale=small?2./q[0]:2.*std::atan2(s,q[0])/s;
 Vec out(x.size()-1);out.head<3>()=x.head<3>();out.segment<3>(3)=scale*v;out.tail(x.size()-7)=x.tail(x.size()-7);return out;
}
DexterousHandCarry dexterous_init_hand_carry(const DexterousHandModel& m){
 return {Vec::Zero(m.robot().nv()),Vec::Zero(m.geometry().pads.size()),std::vector<V3>(m.geometry().pads.size(),V3::Zero()),false};
}
DexterousHandFrameResult dexterous_solve_hand_frame(const DexterousHandModel& m,const DexterousHandFrameInput& input,
    const DexterousHandCarry& carry,const DexterousHandSequenceOptions& o){
 const int nv=m.robot().nv(),F=m.geometry().pads.size();
 need(input.initial_q.size()==nv&&input.previous_initial_q.size()==nv&&input.contact_joint_weight.size()==nv-6&&carry.q.size()==nv&&carry.active.size()==F&&static_cast<int>(carry.selected_local.size())==F,"hand sequence: input/carry dimensions");
 auto frame=input.frame;auto& ref=frame.targets;
 need(static_cast<int>(ref.pads.size())==F,"hand sequence: pad target dimensions");
 const double hp=carry.has_previous?1.:0.;
 const auto box=dexterous_prepared_bounds(m.robot().lower_limits(),m.robot().upper_limits(),carry.q,carry.has_previous,o.translation_cap,o.joint_cap,1.,input.translation_cap);
 ref.previous_q=carry.q;ref.has_previous=hp;
 for(int i=0;i<F;++i){ref.pads[i].previous=carry.selected_local[i];ref.pads[i].previous_valid=carry.active[i]*ref.pads[i].active*hp;}
 const double free=input.free_weight,a=o.warm_start_previous*(1-free);
 Vec qi=input.initial_q;qi.segment<3>(3)=nearest(qi.segment<3>(3),carry.q.segment<3>(3));
 ref.prior_q=carry.has_previous?Vec(a*carry.q+(1-a)*qi):input.initial_q;
 if(o.contact_wr>0)ref.prior_q.segment<3>(3)=nearest(input.initial_q.segment<3>(3),ref.prior_q.segment<3>(3));
 if(o.contact_wt>0)ref.prior_q.head<3>()=input.initial_q.head<3>();
 if(o.contact_wj>0)ref.prior_q.tail(nv-6)=input.initial_q.tail(nv-6);
#ifdef HTMR_EMR_HAND_COMPILED_CHART
 // jit(step)'s scalar prior-weight fusion materializes free*free_wt,
 // then contracts the prior term and the contact term in this order.
 ref.prior_translation_weight=std::fma(1-free,o.contact_wt,
     std::fma(o.prior_wt,input.prior_scale,free*o.free_wt));
#else
 ref.prior_translation_weight=o.prior_wt*input.prior_scale+free*o.free_wt+(1-free)*o.contact_wt;
#endif
 ref.prior_rotation_weight=free*o.free_wr+(1-free)*o.contact_wr;
 ref.prior_joint_weight=Vec::Constant(nv-6,free*o.free_wj)+(1-free)*input.contact_joint_weight;
 Vec dq=input.initial_q-input.previous_initial_q;
 dq.segment<3>(3)=nearest(input.initial_q.segment<3>(3),input.previous_initial_q.segment<3>(3))-input.previous_initial_q.segment<3>(3);
 ref.reference_step=o.smooth_follow*hp*dq;
 std::array<Vec,3> starts{carry.has_previous?Vec(carry.q+dq):input.initial_q,carry.has_previous?carry.q:input.initial_q,input.initial_q};
 for(auto& q:starts)q=dexterous_card_to_x(q.cwiseMax(box.lower).cwiseMin(box.upper)
#ifdef HTMR_EMR_HAND_COMPILED_CHART
     ,RowExecutionContext::CompiledSolver
#endif
 );
 bool active=false;for(const auto& p:ref.pads)active|=p.active>0;
 const int maxit=active?o.max_iterations:o.free_iterations;
 auto solve_options=o.solve;
#ifdef HTMR_EMR_HAND_COMPILED_CHART
 solve_options.row_context=RowExecutionContext::CompiledSequence;
#endif
 auto solved=dexterous_rescue(starts,[&](const Vec& x){return m.solve(x,frame,box,solve_options,maxit);});
 DexterousHandCarry next;
#ifdef HTMR_EMR_HAND_COMPILED_CHART
 next.q=dexterous_x_to_card(solved.result.x,RowExecutionContext::CompiledSolver);
#else
 next.q=dexterous_x_to_card(solved.result.x);
#endif
 next.has_previous=true;next.active.resize(F);next.selected_local.resize(F);
 need(solved.result.evaluation.selected.size()==F,"hand sequence: missing final selection");
 for(int i=0;i<F;++i){int idx=solved.result.evaluation.selected[i];need(idx>=0&&idx<static_cast<int>(m.geometry().pads[i].samples.size()),"hand sequence: final selected index");next.selected_local[i]=m.geometry().pads[i].samples[idx].point;next.active[i]=ref.pads[i].active;}
 return {std::move(next),std::move(solved)};
}
}
