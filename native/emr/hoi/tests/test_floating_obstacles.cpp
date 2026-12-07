#include "floating_obstacles.hpp"
#include <fstream>
#include <iostream>
using namespace htmr::emr;using namespace htmr::emr::hoi;
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("geometry URDF required");std::ifstream f(argv[1]);auto model=DexterousHandModel::load(f,argv[2]);Eigen::MatrixXd q=Eigen::MatrixXd::Zero(2,model.robot().nv());q(1,0)=.25;
 Eigen::Matrix3d mirror=Eigen::Matrix3d::Identity();mirror(1,1)=-1;
 auto bodies=floating_hand_obstacles(model,q,mirror);if(bodies.empty())throw std::runtime_error("missing other-hand hulls");
 for(const auto&b:bodies){if(b.parts.size()!=1||b.parts[0].size()<4||b.poses.size()!=2)throw std::runtime_error("obstacle layout");if(std::abs(b.poses[1](0,3)-b.poses[0](0,3)+.25)>1e-7)throw std::runtime_error("other scene reflection");}
 HandObjectPartsOptions options;options.near_hand_m.reset();HandObjectPartsTrace trace;auto frames=prepare_hand_convex_parts(bodies,2,{},options,&trace);auto before=frames;
 inflate_floating_obstacles(frames,trace,0,options.max_planes,.0045);
 for(size_t t=0;t<frames.size();++t){if(frames[t].object_radius!=before[t].object_radius+.0045)throw std::runtime_error("bounding sphere inflation");for(size_t p=0;p<trace.reduced.size();++p)for(int h=0;h<options.max_planes;++h){auto k=p*options.max_planes+h;if(h>=int(trace.reduced[p].planes.size())){if(frames[t].object_planes[k].offset!=before[t].object_planes[k].offset)throw std::runtime_error("inert padding inflated");}else if(frames[t].object_planes[k].offset>=before[t].object_planes[k].offset)throw std::runtime_error("active plane not inflated");}}
 std::cout<<"other-hand convex surfaces, float FK reflection, active-only inflation passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
