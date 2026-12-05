// frax f5e87ab ik/constraints.py JointLimits: upper rows precede lower rows.
#include "joint_limits.hpp"
#include <vector>
#include <cmath>
#include <stdexcept>
namespace htmr::emr {
ConstraintRows joint_limits(const Eigen::VectorXd&q,const Eigen::VectorXd&lo,const Eigen::VectorXd&hi,const Eigen::VectorXd&vmin,const Eigen::VectorXd&vmax,int floating,double gain,double penalty){
 const auto n=q.size();if(lo.size()!=n||hi.size()!=n||vmin.size()!=n||vmax.size()!=n||floating<0||!(gain>0))throw std::invalid_argument("JointLimits dimensions/gain");
 std::vector<int>up,down;for(int j=0;j<n;++j){if(std::isfinite(hi[j])||std::isfinite(vmax[j]))up.push_back(j);if(std::isfinite(lo[j])||std::isfinite(vmin[j]))down.push_back(j);}
 const auto rows=up.size()+down.size();if(!rows)throw std::invalid_argument("JointLimits requires rows");
 ConstraintRows r{Eigen::MatrixXd::Zero(rows,n+floating),Eigen::VectorXd(rows),Eigen::VectorXd::Constant(rows,penalty)};int i=0;
 for(auto j:up){r.G(i,j+floating)=1.;r.h[i++]=std::min(vmax[j],gain*(hi[j]-q[j]));}
 for(auto j:down){r.G.row(i).tail(n).setConstant(-0.);r.G(i,j+floating)=-1.;r.h[i++]=-std::max(vmin[j],gain*(lo[j]-q[j]));}return r;
}
}
