#include "trajectory.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){const int T=5000;int active_frame=-1,begins=0;std::vector<FrameProgram>frames;
for(int t=0;t<T;++t){double target=t*.001;frames.push_back({[target,t,&active_frame](const Eigen::VectorXd&q){if(active_frame!=t)throw std::runtime_error("frame context not reset before linearization");Qp p;p.P=Eigen::MatrixXd::Identity(1,1);p.c=Eigen::VectorXd::Constant(1,q[0]-target);p.A.resize(0,1);p.b.resize(0);p.G.resize(0,1);p.h.resize(0);p.penalty.resize(0);return Linearization{p,(q[0]-target)*(q[0]-target)};},{},[t,&active_frame,&begins]{active_frame=t;++begins;}});}
State s{Eigen::VectorXd::Zero(1),{Eigen::VectorXd::Zero(1),Eigen::VectorXd(0),Eigen::VectorXd(0)}};TrajectoryOptions o;o.smooth.accel_weight=Eigen::VectorXd::Zero(1);o.dt=.5;
Integrate integrate=[](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{return q+v*dt;};auto result=retarget_programs(frames,s,integrate,o);auto repeat=retarget_programs(frames,s,integrate,o);if(begins!=2*T)throw std::runtime_error("frame context reset count");if(result.q.rows()!=T||result.q!=repeat.q||result.q(0,0)!=0.)throw std::runtime_error("clip state reset/length mismatch");double expected=0.;for(int t=1;t<T;++t){expected=.25*expected+.75*(t*.001);if(std::abs(result.q(t,0)-expected)>1e-8)throw std::runtime_error("sequential substep output mismatch");}
int init_calls=0,scan_calls=0;
Integrate init_integrate=[&](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{
 if(active_frame!=0)throw std::runtime_error("convergence integrator used during scan");
 ++init_calls;return q+v*dt;
};
Integrate scan_integrate=[&](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{
 if(active_frame==0)throw std::runtime_error("scan integrator used during convergence");
 ++scan_calls;return q+v*dt;
};
s.q[0]=-1.;
const auto phased=retarget_programs(frames,s,init_integrate,scan_integrate,o);
const auto legacy=retarget_programs(frames,s,integrate,o);
if(init_calls==0||scan_calls!=o.steps*(T-1)||phased.q!=legacy.q)
 throw std::runtime_error("phase-specific integration dispatch or legacy compatibility");
}
