#include "activity.hpp"
#include <algorithm>
#include <stdexcept>
#include <limits>

namespace htmr::emr {
Eigen::VectorXd local_collision_activity(const Eigen::VectorXd&h,const Eigen::MatrixXd&mask,const Eigen::VectorXd&prev,double near,double decay){if(h.size()==0||mask.rows()!=h.size()||mask.cols()!=prev.size())throw std::invalid_argument("collision activity dimensions");Eigen::VectorXd activity=Eigen::VectorXd::Constant(prev.size(),-std::numeric_limits<double>::infinity());for(Eigen::Index i=0;i<h.size();++i){double proximity=std::clamp(1.-h[i]/near,0.,1.);for(Eigen::Index j=0;j<prev.size();++j)activity[j]=std::max(activity[j],proximity*mask(i,j));}return activity.cwiseMax(decay*prev);}
}
