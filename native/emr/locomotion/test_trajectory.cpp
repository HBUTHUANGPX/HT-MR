#include "trajectory.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){const int T=5000;std::vector<FrameProgram>frames;
for(int t=0;t<T;++t){double target=t*.001;frames.push_back({[target](const Eigen::VectorXd&q){Qp p;p.P=Eigen::MatrixXd::Identity(1,1);p.c=Eigen::VectorXd::Constant(1,q[0]-target);p.A.resize(0,1);p.b.resize(0);p.G.resize(0,1);p.h.resize(0);p.penalty.resize(0);return Linearization{p,(q[0]-target)*(q[0]-target)};},{}});}
State s{Eigen::VectorXd::Zero(1),{Eigen::VectorXd::Zero(1),Eigen::VectorXd(0),Eigen::VectorXd(0)}};TrajectoryOptions o;o.smooth.accel_weight=Eigen::VectorXd::Zero(1);o.dt=.5;
Integrate integrate=[](const Eigen::VectorXd&q,const Eigen::VectorXd&v,double dt)->Eigen::VectorXd{return q+v*dt;};auto result=retarget_programs(frames,s,integrate,o);auto repeat=retarget_programs(frames,s,integrate,o);if(result.q.rows()!=T||result.q!=repeat.q||result.q(0,0)!=0.)throw std::runtime_error("clip state reset/length mismatch");double expected=0.;for(int t=1;t<T;++t){expected=.25*expected+.75*(t*.001);if(std::abs(result.q(t,0)-expected)>1e-8)throw std::runtime_error("sequential substep output mismatch");}}
