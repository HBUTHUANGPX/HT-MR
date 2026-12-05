#include "hand_postprocess.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
namespace htmr::emr {
namespace {
using Vec=Eigen::VectorXd;
void require(bool ok,const char* message){if(!ok)throw std::invalid_argument(message);}
double round_even(double x){const double f=std::floor(x),d=x-f;return d<.5?f:d>.5?f+1:std::fmod(f,2.)==0?f:f+1;}
Eigen::Vector3d nearest(const Eigen::Vector3d& w,const Eigen::Vector3d& ref,bool compiled){
 if(compiled){
  const double t2=std::fma(w[2],w[2],std::fma(w[0],w[0],w[1]*w[1]));if(t2<1e-6)return w;
  const double t=std::sqrt(t2);const Eigen::Vector3d u=w/t;
  const double k=round_even((std::fma(u[2],ref[2],std::fma(u[1],ref[1],u[0]*ref[0]))-t)/(2*std::numbers::pi));
  return u*std::fma(2*std::numbers::pi,k,t);
 }
 const double t2=w.dot(w);if(t2<1e-6)return w;
 const double t=std::sqrt(t2);const Eigen::Vector3d u=w/t;
 const double k=round_even((u.dot(ref)-t)/(2*std::numbers::pi));
 return u*(t+2*std::numbers::pi*k);
}
}
Eigen::MatrixXd filter_hand_trajectory(const Eigen::MatrixXd& raw,
 const Vec& lower,const Vec& upper,const HandFilterOptions& options,
 const dexterous::MovingFrame* frame,const dexterous::ContactMask* held){
 require(raw.cols()>=6&&raw.rows()>0&&raw.allFinite(),"hand filter: invalid trajectory");
 require(lower.size()==raw.cols()-6&&upper.size()==lower.size()&&
   (lower.array()<=upper.array()).all(),"hand filter: invalid joint limits");
 require(!held||held->size()==static_cast<size_t>(raw.rows()),"hand filter: contact length mismatch");
 Eigen::MatrixXd q;
 const auto arithmetic=options.production_float32?dexterous::TrajectoryArithmetic::Torch:dexterous::TrajectoryArithmetic::Standalone;
 if(options.enabled){
  q=dexterous::savgol_trajectory(raw,options.window,options.order,options.mode,frame,arithmetic);
  if(held){
   const auto world=dexterous::savgol_trajectory(raw,options.window,options.order,options.mode,nullptr,arithmetic);
   q=dexterous::contact_blend(q,world,*held,options.window);
  }
 }else q=dexterous::savgol_trajectory(raw,1,0,dexterous::SavgolMode::Interp,nullptr,arithmetic);
 for(Eigen::Index t=0;t<q.rows();++t)
  for(Eigen::Index j=0;j<lower.size();++j){
   const double lo=options.production_float32?double(float(lower[j])):lower[j];
   const double hi=options.production_float32?double(float(upper[j])):upper[j];
   q(t,j+6)=std::clamp(q(t,j+6),lo,hi);
  }
 return q;
}
std::vector<DexterousHandFrameResult> polish_hand_trajectory(
 const DexterousHandModel& model,const std::vector<DexterousHandFrameInput>& inputs,
 const Eigen::MatrixXd& reference,const DexterousHandSequenceOptions& sequence,
 const HandPolishOptions& options){
 const int nv=model.robot().nv(),pads=model.geometry().pads.size();
 require(reference.rows()==static_cast<Eigen::Index>(inputs.size())&&reference.cols()==nv&&
   reference.allFinite(),"hand polish: reference shape or values");
 require(options.iterations>=0&&options.translation_box>=0&&options.joint_box>=0,
   "hand polish: invalid bounds or iteration count");
 std::vector<DexterousHandFrameResult> out;out.reserve(inputs.size());
 auto carry=dexterous_init_hand_carry(model);
 for(size_t t=0;t<inputs.size();++t){
  const auto& input=inputs[t];auto frame=input.frame;auto& ref=frame.targets;
  require(input.initial_q.size()==nv&&input.previous_initial_q.size()==nv&&
    static_cast<int>(ref.pads.size())==pads,"hand polish: frame dimensions");
  const double hp=carry.has_previous?1.:0.;
  auto bounds=dexterous_prepared_bounds(model.robot().lower_limits(),model.robot().upper_limits(),
    carry.q,carry.has_previous,sequence.translation_cap,sequence.joint_cap,1.,input.translation_cap);
  const Vec qr=reference.row(t).transpose();Vec delta=Vec::Constant(nv,options.joint_box);
  delta.head<3>().setConstant(options.translation_box);delta.segment<3>(3).setConstant(1e3);
  bounds.lower=bounds.lower.cwiseMax(qr-delta);
  bounds.upper=bounds.upper.cwiseMin(qr+delta).cwiseMax(bounds.lower);
  ref.previous_q=carry.q;ref.has_previous=hp;
  for(int p=0;p<pads;++p){ref.pads[p].previous=carry.selected_local[p];
   ref.pads[p].previous_valid=carry.active[p]*ref.pads[p].active*hp;}
  ref.prior_q=qr;ref.prior_translation_weight=options.translation_weight;
  ref.prior_rotation_weight=options.rotation_weight;
  ref.prior_joint_weight=Vec::Constant(nv-6,options.joint_weight);
  Vec dq=input.initial_q-input.previous_initial_q;
  dq.segment<3>(3)=nearest(input.initial_q.segment<3>(3),input.previous_initial_q.segment<3>(3),options.compiled_sequence)-input.previous_initial_q.segment<3>(3);
  ref.reference_step=sequence.smooth_follow*hp*dq;
  auto solve_options=sequence.solve;
  const auto chart_context=options.compiled_sequence?RowExecutionContext::CompiledSequence:RowExecutionContext::Materialized;
  if(options.compiled_sequence)solve_options.row_context=RowExecutionContext::CompiledSequence;
  auto result=model.solve(dexterous_card_to_x(qr.cwiseMax(bounds.lower).cwiseMin(bounds.upper),chart_context),
    frame,bounds,solve_options,options.iterations);
  carry.q=dexterous_x_to_card(result.x,chart_context);carry.has_previous=true;
  require(result.evaluation.selected.size()==pads,"hand polish: missing contact selections");
  for(int p=0;p<pads;++p){const int i=result.evaluation.selected[p];
   require(i>=0&&i<static_cast<int>(model.geometry().pads[p].samples.size()),"hand polish: invalid contact selection");
   carry.selected_local[p]=model.geometry().pads[p].samples[i].point;carry.active[p]=ref.pads[p].active;}
  out.push_back({carry,{std::move(result),false}});
 }
 return out;
}
}
