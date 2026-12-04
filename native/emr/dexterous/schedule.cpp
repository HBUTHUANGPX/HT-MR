#include "schedule.hpp"
#include <algorithm>
#include <limits>
#include <stdexcept>
#include <vector>
namespace htmr::emr {
namespace {
Eigen::VectorXd wrist_steps(const Eigen::MatrixXd&q){
 if(q.cols()<3||!q.rows())throw std::invalid_argument("initializer must contain wrist translation frames");
 Eigen::VectorXd step=Eigen::VectorXd::Zero(q.rows());
 for(Eigen::Index t=1;t<q.rows();++t)step[t]=(q.row(t).head(3)-q.row(t-1).head(3)).cwiseAbs().maxCoeff();
 return step;
}
}
Eigen::VectorXd dexterous_prior_scale(const Eigen::MatrixXd&q,double cap,double low,double high){
 auto step=wrist_steps(q);for(auto&v:step)v=std::clamp((v/cap-low)/(high-low),0.,1.);return step;
}
Eigen::VectorXd dexterous_follow_cap(const Eigen::MatrixXd&q,double cap,double follow){
 Eigen::VectorXd out=Eigen::VectorXd::Constant(q.rows(),cap);
 if(follow>0.){auto step=wrist_steps(q);for(Eigen::Index t=0;t<q.rows();++t)out[t]=std::max(cap,follow*step[t]);}
 return out;
}
Eigen::VectorXd dexterous_free_weight(const Eigen::ArrayXX<bool>&active,int ramp){
 const auto frames=active.rows();Eigen::VectorXd out=Eigen::VectorXd::Ones(frames);
 std::vector<Eigen::Index> contacts;for(Eigen::Index t=0;t<frames;++t)if(active.row(t).any())contacts.push_back(t);
 if(contacts.empty())return out;
 // Same integer nearest-anchor distance as the source's dense T x contacts
 // array, without allocating that temporary.
 std::size_t next=0;for(Eigen::Index t=0;t<frames;++t){while(next+1<contacts.size()&&contacts[next+1]<=t)++next;
  auto distance=std::abs(t-contacts[next]);if(next+1<contacts.size())distance=std::min(distance,std::abs(t-contacts[next+1]));
  out[t]=std::clamp(static_cast<double>(distance)/std::max(ramp,1),0.,1.);
 }return out;
}
Eigen::MatrixXd dexterous_contact_joint_weight(Eigen::Index frames,Eigen::Index joints,double weight){return Eigen::MatrixXd::Constant(frames,joints,weight);}
int dexterous_plane_bucket(int planes){for(int b=16;;){if(planes<=b)return b;const auto larger=static_cast<long long>(b)*3/2;if(planes<=larger){if(larger>std::numeric_limits<int>::max())throw std::overflow_error("plane bucket overflow");return static_cast<int>(larger);}if(b>std::numeric_limits<int>::max()/2)throw std::overflow_error("plane bucket overflow");b*=2;}}
}
