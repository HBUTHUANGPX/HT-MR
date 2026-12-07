#include "emr/profiling.hpp"
#include "link_floor.hpp"
#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <cmath>
namespace htmr::emr {
LinkFloorRows link_point_floor(const RobotKinematics& robot, const RobotPose& pose,
    const std::vector<LinkFloorPoints>& links, int count,
    double gain, double penalty, double margin) {HTMR_PROFILE_SCOPE("rows.link_floor");
  if (links.empty()) throw std::invalid_argument("LinkPointFloorConstraint needs non-empty point arrays");
  for (const auto& link : links) {
    if (link.points.empty()) throw std::invalid_argument("LinkPointFloorConstraint needs non-empty point arrays");
    count=std::min(count,static_cast<int>(link.points.size()));
  }
  if (count<=0) throw std::invalid_argument("LinkPointFloorConstraint selection must be non-empty");
  LinkFloorRows out;
  const auto n=static_cast<Eigen::Index>(links.size()*count);
  out.rows={Eigen::MatrixXd(n,robot.nv()),Eigen::VectorXd(n),Eigen::VectorXd::Constant(n,penalty)};
  for (std::size_t l=0;l<links.size();++l) {
    const auto& link=links[l];
    const auto tf=robot.frame(pose,link.link_id>=0?link.link_id:robot.link_id(link.link));
    thread_local std::vector<double> heights; heights.resize(link.points.size());
    thread_local std::vector<int> order; order.resize(link.points.size());
    std::iota(order.begin(),order.end(),0);
    for (std::size_t i=0;i<link.points.size();++i)
#if defined(__linux__) && defined(__x86_64__)
      heights[i]=tf(2,3)+std::fma(tf(2,2),link.points[i][2],std::fma(tf(2,1),link.points[i][1],tf(2,0)*link.points[i][0]));
#else
      heights[i]=tf(2,3)+tf.block<1,3>(2,0).dot(link.points[i]);
#endif
    std::stable_sort(order.begin(),order.end(),[&](int a,int b){return heights[a]<heights[b];});
    order.resize(count);
    out.selected.push_back(order);
    for (int j=0;j<count;++j) {
      const auto row=static_cast<Eigen::Index>(l*count+j);
      out.rows.G.row(row)=-robot.jacobian(pose,link.link_id>=0?link.link_id:robot.link_id(link.link),link.points[order[j]]).row(2);
      out.rows.h[row]=gain*(heights[order[j]]-margin);
    }
  }
  return out;
}
}
