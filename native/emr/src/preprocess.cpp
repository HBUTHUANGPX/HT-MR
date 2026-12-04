// EMR 67ad41c, tasks/locomotion/engine.py helpers; Apache-2.0.
#include "htmr/emr/preprocess.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
std::vector<std::pair<std::size_t,std::size_t>> contact_intervals(const std::vector<bool>&m,int min_frames){
 std::vector<std::pair<std::size_t,std::size_t>> out;
 for(std::size_t a=0;a<m.size();){if(!m[a]){++a;continue;}auto b=a+1;while(b<m.size()&&m[b])++b;if(static_cast<long long>(b-a)>=min_frames)out.emplace_back(a,b);a=b;}return out;
}
std::vector<std::vector<double>> contact_weights(const std::vector<std::vector<bool>>&c,int min_frames,int blend,int ramp){
 if(c.empty())return {};const auto feet=c.front().size();for(const auto&r:c)if(r.size()!=feet)throw std::invalid_argument("ragged contact array");
 std::vector<std::vector<double>> out(c.size(),std::vector<double>(feet));const int k=std::max(blend,0),r=std::max(ramp,0);
 for(std::size_t f=0;f<feet;++f){std::vector<bool>mask;for(const auto&row:c)mask.push_back(row[f]);
 for(auto[a,b]:contact_intervals(mask,min_frames)){const auto e=std::min(b+static_cast<std::size_t>(k),c.size());for(auto t=a;t<e;++t){double w=1.;if(t<b && t-a<static_cast<std::size_t>(r))w=.5-.5*std::cos(std::numbers::pi*static_cast<double>(t-a+1)/(r+1));if(t>=b)w=.5+.5*std::cos(std::numbers::pi*static_cast<double>(t-b+1)/(k+1));out[t][f]=std::max(out[t][f],w);}}}return out;
}
static double distance(const Point3&a,const Point3&b){const double x=a[0]-b[0],y=a[1]-b[1],z=a[2]-b[2];return std::sqrt(x*x+y*y+z*z);}
std::vector<std::size_t> farthest_points(const std::vector<Point3>&p,int k){
 if(k<=0||static_cast<std::size_t>(k)>=p.size()){std::vector<std::size_t>out(p.size());std::iota(out.begin(),out.end(),0);return out;}
 std::vector<std::size_t>out{0};std::vector<double>d;for(const auto&v:p)d.push_back(distance(v,p[0]));
 for(int i=1;i<k;++i){const auto j=static_cast<std::size_t>(std::max_element(d.begin(),d.end())-d.begin());out.push_back(j);for(std::size_t n=0;n<p.size();++n)d[n]=std::min(d[n],distance(p[n],p[j]));}return out;
}
double chain_length(const std::vector<Point3>&p){if(p.empty())throw std::invalid_argument("need at least one array to stack");double total=0.;for(std::size_t i=1;i<p.size();++i)total+=distance(p[i],p[i-1]);return total;}
}
