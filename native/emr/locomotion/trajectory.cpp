#include "trajectory.hpp"
#include <stdexcept>
namespace htmr::emr {
TrajectoryResult retarget_programs(const std::vector<FrameProgram>&frames,const State&initial,const Integrate&convergence_integrate,const Integrate&scan_integrate,const TrajectoryOptions&o,const Activity&activity){
 if(frames.empty())throw std::out_of_range("first frame required");if(o.steps<=0)throw std::invalid_argument("positive substeps required");
 if(o.qp.fast)reset_fast_solver();
 if(frames.front().begin_frame)frames.front().begin_frame();
 auto first=converge(initial,frames.front().linearize,convergence_integrate,o.converge_max_iters,o.converge_dt,o.converge_tol,o.qp);
 const auto nv=initial.warm.x.size();SmoothState state{first.state,Eigen::MatrixXd::Zero(o.steps,nv),Eigen::VectorXd::Zero(nv)};
 TrajectoryResult result{Eigen::MatrixXd(frames.size(),initial.q.size()),first.iterations};result.q.row(0)=state.state.q.transpose();
 for(std::size_t t=1;t<frames.size();++t){if(frames[t].begin_frame)frames[t].begin_frame();Eigen::VectorXd act=activity?activity(state.state.q,state.activity):state.activity;state=smooth_step(state,frames[t].linearize,scan_integrate,o.dt,o.smooth,act,frames[t].root_velocity,o.qp);result.q.row(t)=state.state.q.transpose();}return result;
}
TrajectoryResult retarget_programs(const std::vector<FrameProgram>&frames,const State&initial,const Integrate&integrate,const TrajectoryOptions&o,const Activity&activity){return retarget_programs(frames,initial,integrate,integrate,o,activity);}
}
