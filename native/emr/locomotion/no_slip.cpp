#include "emr/profiling.hpp"
// EMR locomotion/constraints.py NoSlipTask, centroid XY then per-point Z.
#include "no_slip.hpp"
#include "htmr/emr/math.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
namespace htmr::emr {
TaskRows no_slip(const std::vector<FootPoint>&points,const Eigen::VectorXd&contact,const NoSlipOptions&o){HTMR_PROFILE_SCOPE("rows.no_slip");
 if(points.empty())throw std::invalid_argument("NoSlipTask needs points");const auto nv=points[0].jacobian.cols();int feet=0;
 for(const auto&p:points){feet=std::max(feet,p.foot+1);if(p.foot<0||p.jacobian.rows()!=3||p.jacobian.cols()!=nv)throw std::invalid_argument("NoSlip point shape");}
 if(contact.size()!=feet)throw std::invalid_argument("NoSlip contact shape");
 thread_local std::vector<double>low;low.assign(feet,std::numeric_limits<double>::infinity());for(const auto&p:points)low[p.foot]=std::min(low[p.foot],p.z);
 auto shares=[&](double sigma)->const std::vector<double>&{thread_local std::vector<double>e,sum;e.resize(points.size());sum.assign(feet,0.);for(std::size_t k=0;k<points.size();++k){
#if defined(__linux__) && defined(__x86_64__)
 // sigma is a static original task parameter: XLA folds its reciprocal.
 e[k]=xla_exp(-(points[k].z-low[points[k].foot])*(1./sigma));
#else
 e[k]=std::exp(-(points[k].z-low[points[k].foot])/sigma);
#endif
 sum[points[k].foot]+=e[k];}for(std::size_t k=0;k<points.size();++k)e[k]/=sum[points[k].foot];return e;};
 const auto& p=shares(o.sigma);const auto rows=2*feet+(o.plant_weight>0?points.size():0);TaskRows t{Eigen::MatrixXd::Zero(rows,nv),Eigen::VectorXd::Zero(rows),Eigen::VectorXd::Zero(rows)};
 for(std::size_t k=0;k<points.size();++k)t.J.middleRows(2*points[k].foot,2)+=p[k]*points[k].jacobian.topRows(2);
 for(int f=0;f<feet;++f)t.weight.segment(2*f,2).setConstant(o.weight*std::sqrt(std::max(contact[f],0.)));
 if(o.plant_weight>0){const auto& plant=shares(o.plant_sigma.value_or(o.sigma));for(std::size_t k=0;k<points.size();++k){const auto r=2*feet+k;t.J.row(r)=points[k].jacobian.row(2);t.desired[r]=-o.plant_gain*(points[k].z-o.plant_margin);t.weight[r]=o.plant_weight*std::sqrt(std::max(contact[points[k].foot],0.)*plant[k]);}}
 return t;
}
}
