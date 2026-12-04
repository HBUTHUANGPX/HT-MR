#include "clusters.hpp"
#include <algorithm>
#include <functional>
#include <map>
#include <stdexcept>
namespace htmr::emr {
Clusters clusters_of(const std::vector<Eigen::Vector3d>&points,const std::vector<int>&link,int size,int pad){
 if(points.size()!=link.size()||points.empty()||size<1||pad<1)throw std::invalid_argument("invalid cluster inputs");
 std::map<int,std::vector<int>> by_link;for(std::size_t i=0;i<link.size();++i)by_link[link[i]].push_back(i);
 Clusters out;
 std::function<void(std::vector<int>,int)> split=[&](std::vector<int>idx,int owner){
 if(idx.size()>static_cast<std::size_t>(size)){Eigen::Vector3d lo=points[idx[0]],hi=lo;for(int i:idx){lo=lo.cwiseMin(points[i]);hi=hi.cwiseMax(points[i]);}Eigen::Index axis;(hi-lo).maxCoeff(&axis);std::stable_sort(idx.begin(),idx.end(),[&](int a,int b){return points[a][axis]<points[b][axis];});auto mid=idx.begin()+idx.size()/2;std::vector<int>right(mid,idx.end());idx.erase(mid,idx.end());split(std::move(idx),owner);split(std::move(right),owner);return;}
 if(idx.size()>static_cast<std::size_t>(pad))throw std::invalid_argument("cluster exceeds padding");
 Eigen::Vector3d c=Eigen::Vector3d::Zero();for(int i:idx)c+=points[i];c/=static_cast<double>(idx.size());double radius=0.;for(int i:idx)radius=std::max(radius,(points[i]-c).norm());
 std::vector<bool>mask(pad,false);std::fill(mask.begin(),mask.begin()+idx.size(),true);idx.resize(pad,idx.front());out.members.push_back(std::move(idx));out.mask.push_back(std::move(mask));out.centres.push_back(c);out.radii.push_back(radius);out.links.push_back(owner);
 };
 for(auto&[owner,idx]:by_link)split(idx,owner);return out;
}
}
