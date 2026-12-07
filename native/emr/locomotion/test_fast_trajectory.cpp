#include "runner.hpp"
#include <cstring>
#include <iostream>
#include <stdexcept>
using namespace htmr::emr;
namespace { int resets=0; }
// Observe the real reset boundary without exposing test hooks in production.
extern "C" void real_reset() asm("__real__ZN4htmr3emr17reset_fast_solverEv");
extern "C" void wrapped_reset() asm("__wrap__ZN4htmr3emr17reset_fast_solverEv");
extern "C" void wrapped_reset(){++resets;real_reset();}
void check(bool ok,const char*msg){if(!ok)throw std::runtime_error(msg);}
bool same(const TrajectoryResult&a,const TrajectoryResult&b){return a.initialization_iterations==b.initialization_iterations&&a.q.rows()==b.q.rows()&&a.q.cols()==b.q.cols()&&std::memcmp(a.q.data(),b.q.data(),a.q.size()*sizeof(double))==0;}
int main(int argc,char**argv){
 if(argc!=2)return 2;if(!fast_solver_available())return 77;
 RunnerOptions ro;ro.repository_root=argv[1];LocomotionRunner runner(ro);const auto&r=runner.robot();
 auto s=runner.settings(30.);s.trajectory.converge_max_iters=6;
 Eigen::VectorXd initial=Eigen::VectorXd::Zero(r.nq());initial[2]=1.;initial[3]=1.;
 const auto pose=r.forward(initial);EngineFrame frame;
 for(const auto&track:s.tracks){auto tf=r.frame(pose,track.link);frame.targets.push_back({tf.topRightCorner<3,1>(),tf.topLeftCorner<3,3>()});}
 std::vector<EngineFrame> frames(3,frame);for(size_t i=0;i<frames.size();++i)for(auto&t:frames[i].targets)t.position.x()+=.005*i;
 const auto baseline=retarget_target_frames(r,initial,frames,s);check(resets==0,"default path reset FAST");
 for(int steps:{1,2}){
  auto fast=s;fast.fast=true;fast.trajectory.steps=steps;fast.trajectory.qp.eps_abs=2e-5;
  auto first=retarget_target_frames(r,initial,frames,fast);check(first.q.allFinite(),"FAST trajectory nonfinite");
  check(resets==2*steps-1,"FAST reset missing or called per substep");
  auto repeat=retarget_target_frames(r,initial,frames,fast);check(same(first,repeat),"FAST trajectory cache leaked across calls");
  check(resets==2*steps,"FAST repeat reset count");
 }
 const auto after=retarget_target_frames(r,initial,frames,s);check(same(baseline,after),"FAST contaminated default trajectory");
#ifdef HTMR_EMR_XLA_AVX_GEMM
 // The one-substep exception must not weaken the strict default profile.
 s.trajectory.steps=1;bool rejected=false;try{retarget_target_frames(r,initial,frames,s);}catch(const std::invalid_argument&){rejected=true;}check(rejected,"default WholeOffline accepted one substep");
#endif
 std::cout<<"FAST steps 1/2, WholeOffline integration, per-trajectory reset, default byte isolation passed\n";
}
