#include "point_floor.hpp"
#include <algorithm>
#include <numeric>
#include <stdexcept>
namespace htmr::emr {
ConstraintRows point_floor(const Eigen::VectorXd&z,const Eigen::MatrixXd&J,double gain,double penalty,double margin,int max_rows){
 if(z.size()==0||J.rows()!=z.size())throw std::invalid_argument("PointFloorConstraint requires points and Jacobians");
 std::vector<int>order(z.size());std::iota(order.begin(),order.end(),0);
 if(max_rows>=0&&max_rows<z.size()){std::stable_sort(order.begin(),order.end(),[&](int a,int b){return z[a]<z[b];});order.resize(max_rows);}
 ConstraintRows r{Eigen::MatrixXd(order.size(),J.cols()),Eigen::VectorXd(order.size()),Eigen::VectorXd::Constant(order.size(),penalty)};
 for(std::size_t i=0;i<order.size();++i){r.G.row(i)=-J.row(order[i]);r.h[i]=gain*(z[order[i]]-margin);}return r;
}
}
