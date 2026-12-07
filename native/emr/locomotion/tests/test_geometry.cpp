#include "geometry.hpp"
#include "point_floor.hpp"
#include <stdexcept>
using namespace htmr::emr;
int main(){auto[a,b]=segment_closest_points({0,0,0},{1,0,0},{.5,1,0},{.5,2,0});if(a!=Eigen::Vector3d(.5,0,0)||b!=Eigen::Vector3d(.5,1,0))throw std::runtime_error("segment clamping");auto[c,d]=segment_closest_points({0,0,0},{0,0,0},{1,0,0},{1,0,0});if(c!=Eigen::Vector3d::Zero()||d!=Eigen::Vector3d(1,0,0))throw std::runtime_error("degenerate segments");Eigen::VectorXd z(3);z<<2,1,1;Eigen::MatrixXd J=Eigen::MatrixXd::Identity(3,3);auto r=point_floor(z,J,10,1e6,.1,2);if(r.G(0,1)!=-1||r.G(1,2)!=-1||r.h[0]!=9)throw std::runtime_error("floor stable row ordering");}
